#include "pyro_ins_drv.h"

#include <cmath>

#include "dsp/quaternion_math_functions.h"

namespace pyro
{
namespace
{
constexpr float rad_to_deg = 180.0f / PI;

bool expired(const uint32_t now, const uint32_t last, const uint32_t stale_ms)
{
    return now - last >= pdMS_TO_TICKS(stale_ms);
}

} // namespace

ins_drv_t::ins_drv_t(const char *task_name) : _task(*this, task_name) {}

status_t ins_drv_t::init(imu_raw_drv &imu, const ins_config_t &config)
{
    if (_task.active())
        return PYRO_ALREADY_INIT;
    if (!ins_attitude_t::valid_direction(config.direct) ||
        !std::isfinite(config.max_sample_gap_s) ||
        config.max_sample_gap_s <= 0.0f || !std::isfinite(config.g_norm) ||
        config.g_norm <= 0.0f || config.stale_ms == 0U)
    {
        return PYRO_PARAM_ERROR;
    }

    _raw    = &imu;
    _fused  = nullptr;
    _source = source_t::RAW;

    if (!_raw->init())
        return PYRO_ERROR;

    return start(config);
}

status_t ins_drv_t::init(imu_fused_drv &imu, const ins_config_t &config)
{
    /* 融合类忽略 config.direct / max_sample_gap_s；
     * PolarisM1 的方向只由 polaris_m1_config_t::direct 决定。 */
    if (_task.active())
        return PYRO_ALREADY_INIT;
    if (!std::isfinite(config.g_norm) || config.g_norm <= 0.0f ||
        config.stale_ms == 0U)
    {
        return PYRO_PARAM_ERROR;
    }

    _raw    = nullptr;
    _fused  = &imu;
    _source = source_t::FUSED;

    if (!_fused->init())
        return PYRO_ERROR;

    return start(config);
}

status_t ins_drv_t::start(const ins_config_t &config)
{
    _config = config;
    invalidate();
    const status_t status = _task.start();
    // task_base_t::start() 在 xTaskCreate 失败时也可能返回 PYRO_OK。
    return status == PYRO_OK && !_task.active() ? PYRO_ERROR : status;
}

status_t ins_drv_t::request(const uint8_t mask)
{
    if (_source != source_t::FUSED || _fused == nullptr)
        return PYRO_NOT_FOUND;
    return _fused->request(mask);
}

status_t ins_drv_t::apply_config(const imu_runtime_config_t &config)
{
    if (_source == source_t::RAW && _raw != nullptr)
        return _raw->apply_config(config);
    if (_source == source_t::FUSED && _fused != nullptr)
        return _fused->apply_config(config);
    return PYRO_NOT_FOUND;
}

status_t ins_drv_t::set_passive(const bool passive)
{
    imu_runtime_config_t config;
    config.set_passive = true;
    config.passive     = passive;
    return apply_config(config);
}

status_t ins_drv_t::set_rate(const uint16_t rate_hz)
{
    imu_runtime_config_t config;
    config.set_rate = true;
    config.rate_hz  = rate_hz;
    return apply_config(config);
}

status_t ins_drv_t::set_direction(const uint8_t direction)
{
    imu_runtime_config_t config;
    config.set_direction = true;
    config.direction     = direction;
    return apply_config(config);
}

status_t ins_drv_t::set_active_mask(const uint8_t active_mask)
{
    imu_runtime_config_t config;
    config.set_active_mask = true;
    config.active_mask     = active_mask;
    return apply_config(config);
}

bool ins_drv_t::poll_config_response(imu_config_response_t &response)
{
    if (_source == source_t::RAW && _raw != nullptr)
        return _raw->poll_config_response(response);
    if (_source == source_t::FUSED && _fused != nullptr)
        return _fused->poll_config_response(response);
    return false;
}

void ins_drv_t::run_task()
{
    if (_source == source_t::RAW) {
        if (_raw == nullptr)
            return;

        // 原始类优先使用器件标定得到的重力模长。
        float gravity = _raw->read_imu_data().cali.g_norm;
        if (!std::isfinite(gravity) || gravity <= 0.0f)
            gravity = _config.g_norm;
        if (_attitude.init(_config.direct, gravity,
                           _config.max_sample_gap_s) != PYRO_OK)
            return;
    }
    else if (_source == source_t::FUSED) {
        if (_fused == nullptr)
            return;
    }
    else
    {
        return;
    }

    _acc_time  = {};
    _gyro_time = {};

    _fused_seen         = false;
    _fused_tick         = 0U;
    _heading_set        = false;
    _last_yaw           = 0.0f;
    _heading_correction = {1.0f, 0.0f, 0.0f, 0.0f};

    TickType_t wake = xTaskGetTickCount();
    for (;;)
    {
        update();
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(1U));
    }
}

void ins_drv_t::update()
{
    if (_source == source_t::RAW)
        update_raw();
    else if (_source == source_t::FUSED)
        update_fused();
}

void ins_drv_t::update_raw()
{
    (void)_raw->read();
    const auto &data = _raw->read_imu_data();
    const uint32_t now = xTaskGetTickCount();
    if ((_acc_time.seen && expired(now, _acc_time.tick, _config.stale_ms)) ||
        (_gyro_time.seen && expired(now, _gyro_time.tick, _config.stale_ms)))
        reset_raw();
    if (data.acc.available() == 0U && data.gyro.available() == 0U)
        return;

    snapshot_t next{};
    ins_attitude_t::update_t step;
    const status_t status = _attitude.update(data, next.attitude, step);
    _raw->assume_acc_point(step.consumed_acc);
    _raw->assume_gyro_point(step.consumed_gyro);
    if (status != PYRO_OK && status != PYRO_WARNING)
    {
        reset_raw();
        return;
    }

    if (step.updated_acc)
        _acc_time = {now, true};
    if (step.updated_gyro)
        _gyro_time = {now, true};
    if (!step.output_ready)
        return;

    next.acc_tick  = _acc_time.tick;
    next.gyro_tick = _gyro_time.tick;
    next.valid     = true;
    publish(next);
}

void ins_drv_t::update_fused()
{
    const uint32_t now = xTaskGetTickCount();
    if (!_fused->read())
    {
        if (_fused_seen && expired(now, _fused_tick, _config.stale_ms))
            reset_fused();
        return;
    }

    const imu_fused_drv::data_t &data = _fused->read_imu_data();
    if (!data.quat_valid || !data.acc_valid || !data.gyro_valid ||
        expired(now, data.tick, _config.stale_ms))
    {
        reset_fused();
        return;
    }

    quaternion_t quat{};
    for (uint8_t i = 0U; i < 4U; ++i)
        quat[i] = data.quat[i];

    if (_config.zero_heading)
    {
        if (!_heading_set)
        {
            // 首次对准以当前航向为零，模块复位后接续最近一次航向。
            const float half =
                0.5f * (_last_yaw - ins_attitude_t::yaw_angle(quat));
            _heading_correction = {std::cos(half), 0.0f, 0.0f, std::sin(half)};
            _heading_set        = true;
        }
        quaternion_t corrected{};
        arm_quaternion_product_single_f32(_heading_correction.data(),
                                          quat.data(), corrected.data());
        quat = corrected;
    }

    snapshot_t next{};
    const vector_t accel_b = {data.accel_b[0], data.accel_b[1],
                              data.accel_b[2]};
    const vector_t gyro_b  = {data.gyro_b[0], data.gyro_b[1], data.gyro_b[2]};
    ins_attitude_t::fill_output(quat, accel_b, gyro_b, _config.g_norm,
                                next.attitude);

    next.acc_tick  = data.tick;
    next.gyro_tick = data.tick;
    next.valid     = true;

    _last_yaw   = next.attitude.angles_rad[2];
    _fused_tick = data.tick;
    _fused_seen = true;

    publish(next);
}

void ins_drv_t::publish(const snapshot_t &next)
{
    taskENTER_CRITICAL();
    _snapshot = next;
    taskEXIT_CRITICAL();
}

void ins_drv_t::invalidate()
{
    taskENTER_CRITICAL();
    _snapshot.valid = false;
    taskEXIT_CRITICAL();
}

void ins_drv_t::reset_raw()
{
    invalidate();
    (void)_attitude.reset();
    _acc_time  = {};
    _gyro_time = {};
}

void ins_drv_t::reset_fused()
{
    invalidate();
    _heading_set = false;
    _fused_seen  = false;
}

bool ins_drv_t::copy_snapshot(snapshot_t &result) const
{
    taskENTER_CRITICAL();
    result = _snapshot;
    taskEXIT_CRITICAL();

    const uint32_t now = xTaskGetTickCount();
    return result.valid && !expired(now, result.acc_tick, _config.stale_ms) &&
           !expired(now, result.gyro_tick, _config.stale_ms);
}

status_t ins_drv_t::get_vector(vector_t output_t::*field, float *x, float *y,
                               float *z, float scale, bool reverse) const
{
    if (x == nullptr || y == nullptr || z == nullptr)
        return PYRO_ERROR;
    snapshot_t data;
    if (!copy_snapshot(data))
        return PYRO_NOT_FOUND;

    const auto &vector = data.attitude.*field;
    *x = vector[reverse ? 2U : 0U] * scale;
    *y = vector[1] * scale;
    *z = vector[reverse ? 0U : 2U] * scale;
    return PYRO_OK;
}

status_t ins_drv_t::get_angles_b(float *yaw, float *pitch, float *roll)
{
    return get_angles_n(yaw, pitch, roll);
}

status_t ins_drv_t::get_angles_n(float *yaw, float *pitch, float *roll)
{
    return get_vector(&output_t::angles_rad, yaw, pitch, roll, rad_to_deg,
                      true);
}

status_t ins_drv_t::get_rads_b(float *yaw, float *pitch, float *roll)
{
    return get_rads_n(yaw, pitch, roll);
}

status_t ins_drv_t::get_rads_n(float *yaw, float *pitch, float *roll)
{
    return get_vector(&output_t::angles_rad, yaw, pitch, roll, 1.0f, true);
}

status_t ins_drv_t::get_gyro_b(float *yaw, float *pitch, float *roll)
{
    return get_vector(&output_t::gyro_b, yaw, pitch, roll, 1.0f, true);
}

status_t ins_drv_t::get_gyro_n(float *yaw, float *pitch, float *roll)
{
    return get_vector(&output_t::gyro_n, yaw, pitch, roll, 1.0f, true);
}

status_t ins_drv_t::get_accel_b(float *x, float *y, float *z)
{
    return get_vector(&output_t::accel_b, x, y, z);
}

status_t ins_drv_t::get_accel_n(float *x, float *y, float *z)
{
    return get_vector(&output_t::accel_n, x, y, z);
}

status_t ins_drv_t::get_accel_without_g_b(float *x, float *y, float *z)
{
    return get_vector(&output_t::linear_b, x, y, z);
}

status_t ins_drv_t::get_accel_without_g_n(float *x, float *y, float *z)
{
    return get_vector(&output_t::linear_n, x, y, z);
}

status_t ins_drv_t::get_quaternion(float *q0, float *q1, float *q2, float *q3)
{
    if (q0 == nullptr || q1 == nullptr || q2 == nullptr || q3 == nullptr)
        return PYRO_ERROR;
    snapshot_t data;
    if (!copy_snapshot(data))
        return PYRO_NOT_FOUND;

    *q0 = data.attitude.quat[0];
    *q1 = data.attitude.quat[1];
    *q2 = data.attitude.quat[2];
    *q3 = data.attitude.quat[3];
    return PYRO_OK;
}
} // namespace pyro
