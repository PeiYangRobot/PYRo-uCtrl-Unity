#include "pyro_polaris_m1_drv.h"

#include "pyro_imu_mount.h"
#include "pyro_polaris_m1_protocol.h"

namespace pyro
{

/* 上层通过 ins_drv_t 传的通用通道掩码必须与 PolarisM1 的 req_mask 一致。 */
static_assert(imu_request::CHANNEL_ALL == polaris_m1::CHAN_ALL,
              "imu_request mask must match PolarisM1 channel mask");

polaris_m1_drv_t::polaris_m1_drv_t(polaris_m1_link_t &link,
                                   const polaris_m1_config_t &config)
    : _link(link), _config(config),
      _direct(static_cast<uint8_t>(config.direct))
{
}

bool polaris_m1_drv_t::init()
{
    if (!valid_imu_mount(_config.direct))
        return false;
    if (_config.rate_hz > polaris_m1::MAX_RATE_HZ)
        return false;
    if (_config.active_mask > polaris_m1::CHAN_ALL)
        return false;

    if (_link.init() != PYRO_OK)
        return false;

    _direct.store(_config.direct, std::memory_order_relaxed);

    if (_config.send_config)
    {
        uint8_t cmd[8]{};
        const uint8_t mask =
            _link.supports_active_mask() ? _config.active_mask : 0U;

        polaris_m1::make_mode_cmd(cmd, _config.passive ? 1U : 0U,
                                  _config.rate_hz, mask);
        if (_link.send_command(cmd) != PYRO_OK)
            return false;

        polaris_m1::make_direction_cmd(cmd, _config.direct);
        if (_link.send_command(cmd) != PYRO_OK)
            return false;
    }

    _data  = imu_fused_drv::data_t{};
    _ready = true;
    return true;
}

status_t polaris_m1_drv_t::request(const uint8_t mask)
{
    if (mask > polaris_m1::CHAN_ALL)
        return PYRO_PARAM_ERROR;
    if (!_ready)
        return PYRO_ERROR;

    scoped_mutex_t lock(_config_lock);

    uint8_t cmd[8]{};
    /* UART 的 B1 被模块忽略，固定回整帧；这里显式填 0。 */
    const uint8_t payload_mask =
        _link.supports_active_mask() ? mask : 0U;
    polaris_m1::make_request_cmd(cmd, payload_mask);
    return _link.send_command(cmd);
}

polaris_m1_config_t polaris_m1_drv_t::config() const
{
    scoped_mutex_t lock(_config_lock);
    return _config;
}

status_t polaris_m1_drv_t::apply_config(const imu_runtime_config_t &config)
{
    polaris_m1_config_t cfg = this->config();
    if (config.set_passive)
        cfg.passive = config.passive;
    if (config.set_rate)
        cfg.rate_hz = config.rate_hz;
    if (config.set_direction)
        cfg.direct = config.direction;
    if (config.set_active_mask)
        cfg.active_mask = config.active_mask;
    return apply_config(cfg);
}

status_t polaris_m1_drv_t::apply_config(const polaris_m1_config_t &config)
{
    if (!_ready)
        return PYRO_ERROR;
    if (!valid_imu_mount(config.direct) ||
        config.rate_hz > polaris_m1::MAX_RATE_HZ ||
        config.active_mask > polaris_m1::CHAN_ALL)
        return PYRO_PARAM_ERROR;

    scoped_mutex_t lock(_config_lock);

    const bool mode_changed = config.passive != _config.passive ||
                              config.rate_hz != _config.rate_hz ||
                              config.active_mask != _config.active_mask;
    const bool direction_changed = config.direct != _config.direct;

    uint8_t cmd[8]{};
    if (mode_changed)
    {
        const uint8_t mask =
            _link.supports_active_mask() ? config.active_mask : 0U;
        polaris_m1::make_mode_cmd(cmd, config.passive ? 1U : 0U,
                                  config.rate_hz, mask);
        const status_t status = _link.send_command(cmd);
        if (status != PYRO_OK)
            return status;
    }

    if (direction_changed)
    {
        polaris_m1::make_direction_cmd(cmd, config.direct);
        const status_t status = _link.send_command(cmd);
        if (status != PYRO_OK)
            return status;
    }

    _config = config;
    _direct.store(config.direct, std::memory_order_relaxed);
    return PYRO_OK;
}

status_t polaris_m1_drv_t::set_passive(const bool passive)
{
    polaris_m1_config_t cfg = config();
    cfg.passive            = passive;
    return apply_config(cfg);
}

status_t polaris_m1_drv_t::set_rate(const uint16_t rate_hz)
{
    polaris_m1_config_t cfg = config();
    cfg.rate_hz            = rate_hz;
    return apply_config(cfg);
}

status_t polaris_m1_drv_t::set_active_mask(const uint8_t active_mask)
{
    polaris_m1_config_t cfg = config();
    cfg.active_mask        = active_mask;
    return apply_config(cfg);
}

status_t polaris_m1_drv_t::set_direction(const uint8_t direct)
{
    polaris_m1_config_t cfg = config();
    cfg.direct             = direct;
    return apply_config(cfg);
}

bool polaris_m1_drv_t::poll_config_response(imu_config_response_t &response)
{
    polaris_m1_response_t link_response{};
    if (!_link.poll_response(link_response))
        return false;

    response.tick = link_response.tick;
    response.code = link_response.code;
    for (uint8_t i = 0U; i < 8U; ++i)
        response.payload[i] = link_response.payload[i];
    return true;
}

bool polaris_m1_drv_t::read()
{
    if (!_ready)
        return false;

    polaris_m1_sample_t sample{};
    bool updated = false;
    while (_link.poll(sample))
        updated = true;
    if (!updated)
        return false;

    _data.tick       = sample.tick;
    _data.seq        = sample.seq;
    _data.quat_valid = sample.quat_valid;
    for (uint8_t i = 0U; i < 4U; ++i)
        _data.quat[i] = sample.quat[i];

    _data.acc_valid = sample.acc_valid;
    const uint8_t direct = _direct.load(std::memory_order_relaxed);
    if (sample.acc_valid)
        imu_mount_to_body(direct, sample.accel, _data.accel_b);

    _data.gyro_valid = sample.gyro_valid;
    if (sample.gyro_valid)
        imu_mount_to_body(direct, sample.gyro, _data.gyro_b);

    return true;
}

} // namespace pyro
