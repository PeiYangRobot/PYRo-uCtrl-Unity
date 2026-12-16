#include "pyro_polaris_m1_can.h"

#include <cstring>

#include "task.h"

namespace pyro
{
namespace
{
/* 手册 3.2 节：加速度/角速度应在 5 ms 窗口内配对；单路断流 20 ms 视为失效。 */
constexpr uint32_t pair_window_ms  = 5U;
constexpr uint32_t part_timeout_ms = 20U;

/* CAN ID 布局只在本链路内使用。 */
constexpr uint32_t CAN_ID_OFFSET_QUAT = 0U;
constexpr uint32_t CAN_ID_OFFSET_ACC  = 1U;
constexpr uint32_t CAN_ID_OFFSET_GYRO = 2U;
constexpr uint32_t CAN_ID_OFFSET_CMD  = 8U;
constexpr uint32_t CAN_ID_OFFSET_RESP = 9U;

constexpr uint32_t base_id(const uint8_t node_id)
{
    return 0x300U + (static_cast<uint32_t>(node_id) & 0x1FU) * 0x10U;
}

/* CAN 帧布局。字段全是 int16/uint16，自然对齐 2，sizeof 用 static_assert 锁死；
 * 解析时 memcpy 到本地结构体，避免未对齐指针转换和严格别名问题。 */
struct can_quat_frame_t
{
    int16_t q[4]; // [w, x, y, z]
};

struct can_axis_frame_t
{
    uint16_t seq;
    int16_t axis[3];
};

static_assert(sizeof(can_quat_frame_t) == 8U, "CAN quat frame must be 8 bytes");
static_assert(sizeof(can_axis_frame_t) == 8U, "CAN axis frame must be 8 bytes");
} // namespace

polaris_m1_can_t::polaris_m1_can_t(can_drv_t &can, const uint8_t node_id)
    : _can(can), _base_id(base_id(node_id)),
      _quat_buffer(_base_id + CAN_ID_OFFSET_QUAT),
      _acc_buffer(_base_id + CAN_ID_OFFSET_ACC),
      _gyro_buffer(_base_id + CAN_ID_OFFSET_GYRO),
      _resp_buffer(_base_id + CAN_ID_OFFSET_RESP)
{
}

bool polaris_m1_can_t::decode_quat(const uint8_t raw[8])
{
    can_quat_frame_t frame;
    std::memcpy(&frame, raw, sizeof(frame));
    return polaris_m1::decode_quat_values(frame.q, _sample.quat);
}

void polaris_m1_can_t::decode_axis(const uint8_t raw[8], float out[3],
                                   const float scale)
{
    can_axis_frame_t frame;
    std::memcpy(&frame, raw, sizeof(frame));
    _sample.seq = frame.seq;
    polaris_m1::scale_axis(frame.axis, out, scale);
}

status_t polaris_m1_can_t::init()
{
    status_t status = _can.register_rx_msg(&_quat_buffer);
    if (status != PYRO_OK)
        return status;
    status = _can.register_rx_msg(&_acc_buffer);
    if (status != PYRO_OK)
        return status;
    status = _can.register_rx_msg(&_gyro_buffer);
    if (status != PYRO_OK)
        return status;
    return _can.register_rx_msg(&_resp_buffer);
}

status_t polaris_m1_can_t::send_command(const uint8_t payload[8]) {
    return _can.send_msg(_base_id + CAN_ID_OFFSET_CMD, payload);
}

void polaris_m1_can_t::capture_response()
{
    std::array<uint8_t, 8> raw{};
    if (!_resp_buffer.get_data(raw))
        return;

    _resp_buffer.mark_read();
    const uint8_t next =
        static_cast<uint8_t>((_resp_head + 1U) % RESPONSE_QUEUE_SIZE);
    if (next == _resp_tail)
        return; // 队列满，丢新应答

    polaris_m1_response_t &response = _responses[_resp_head];
    response.tick = static_cast<uint32_t>(_resp_buffer.get_last_update_time());
    response.code = raw[0];
    for (uint8_t i = 0U; i < 8U; ++i)
        response.payload[i] = raw[i];
    _resp_head = next;
}

bool polaris_m1_can_t::poll(polaris_m1_sample_t &sample) {
    capture_response();

    bool updated = false;
    std::array<uint8_t, 8> raw{};

    if (_quat_buffer.get_data(raw)) {
        _quat_buffer.mark_read();
        _have_quat = decode_quat(raw.data());
        _quat_tick =
            static_cast<uint32_t>(_quat_buffer.get_last_update_time());
        updated = true;
    }

    if (_acc_buffer.get_data(raw)) {
        _acc_buffer.mark_read();
        decode_axis(raw.data(), _sample.accel,
                    polaris_m1::ACC_MPS2_PER_LSB);
        _acc_tick =
            static_cast<uint32_t>(_acc_buffer.get_last_update_time());
        _have_acc = true;
        updated   = true;
    }

    if (_gyro_buffer.get_data(raw)) {
        _gyro_buffer.mark_read();
        decode_axis(raw.data(), _sample.gyro,
                    polaris_m1::GYRO_RADPS_PER_LSB);
        _gyro_tick =
            static_cast<uint32_t>(_gyro_buffer.get_last_update_time());
        _have_gyro = true;
        updated    = true;
    }

    if (!updated)
        return false;

    /* 5 ms 内配对：acc/gyro 时间戳相差过大说明其中一路丢帧，较旧的一路作废。
     * 单路超过 20 ms 没有新帧也作废，避免陈旧的半帧继续参与融合。 */
    const uint32_t now        = static_cast<uint32_t>(xTaskGetTickCount());
    const uint32_t timeout    = pdMS_TO_TICKS(part_timeout_ms);
    const uint32_t pair_range = pdMS_TO_TICKS(pair_window_ms);

    bool acc_fresh  = _have_acc && (now - _acc_tick) <= timeout;
    bool gyro_fresh = _have_gyro && (now - _gyro_tick) <= timeout;
    if (acc_fresh && gyro_fresh)
    {
        const uint32_t skew = (_acc_tick > _gyro_tick)
                                  ? (_acc_tick - _gyro_tick)
                                  : (_gyro_tick - _acc_tick);
        if (skew > pair_range)
        {
            if (_acc_tick < _gyro_tick)
                acc_fresh = false;
            else
                gyro_fresh = false;
        }
    }

    _sample.quat_valid = _have_quat && (now - _quat_tick) <= timeout;
    _sample.acc_valid  = acc_fresh;
    _sample.gyro_valid = gyro_fresh;
    _sample.tick       = now;

    sample = _sample;
    return true;
}

bool polaris_m1_can_t::poll_response(polaris_m1_response_t &response)
{
    if (_resp_tail == _resp_head)
        return false;

    response   = _responses[_resp_tail];
    _resp_tail = static_cast<uint8_t>((_resp_tail + 1U) % RESPONSE_QUEUE_SIZE);
    return true;
}

} // namespace pyro
