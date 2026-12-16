#include "pyro_polaris_m1_uart.h"

#include <cstring>

#include "pyro_crc.h"
#include "pyro_polaris_m1_protocol.h"
#include "task.h"

namespace pyro
{
namespace
{
constexpr uint32_t cmd_timeout_ms = 5U;
constexpr uint32_t uart_baud      = 921600U;

/* UART 帧格式只在本链路内使用。 */
constexpr uint8_t SYNC0              = 0xA5U;
constexpr uint8_t SYNC1              = 0x5AU;
constexpr uint16_t UART_MEAS_PAYLOAD = 22U;
constexpr uint16_t UART_RESP_PAYLOAD = 8U;
constexpr uint16_t UART_OVERHEAD     = 6U; // 2B 同步 + 2B len + 2B CRC
constexpr uint16_t UART_CMD_FRAME    = UART_OVERHEAD + UART_RESP_PAYLOAD;

/* UART 22B 测量载荷布局（seq 在最前）。字段全是 2 字节，自然对齐 2。 */
struct uart_meas_payload_t
{
    uint16_t seq;
    int16_t q[4];
    int16_t accel[3];
    int16_t gyro[3];
};

static_assert(sizeof(uart_meas_payload_t) == UART_MEAS_PAYLOAD,
              "UART measurement payload must be 22 bytes");

uint16_t read_u16_le(const uint8_t *p)
{
    return static_cast<uint16_t>(static_cast<uint16_t>(p[0]) |
                                 (static_cast<uint16_t>(p[1]) << 8U));
}

/* 8B 指令载荷 → 14B UART 帧（含 CRC）。 */
void build_uart_frame(const uint8_t payload[8], uint8_t frame[UART_CMD_FRAME])
{
    frame[0] = SYNC0;
    frame[1] = SYNC1;
    frame[2] = 0x08U;
    frame[3] = 0x00U;
    std::memcpy(&frame[4], payload, 8U);
    const uint16_t crc = get_crc16_check_sum(frame, 12U, 0xFFFFU);
    frame[12] = static_cast<uint8_t>(crc & 0xFFU);
    frame[13] = static_cast<uint8_t>((crc >> 8U) & 0xFFU);
}
} // namespace

polaris_m1_uart_t::polaris_m1_uart_t(uart_drv_t &uart) : _uart(uart) {}

void polaris_m1_uart_t::decode_payload(const uint8_t *payload)
{
    uart_meas_payload_t frame;
    std::memcpy(&frame, payload, sizeof(frame));

    _sample.seq        = frame.seq;
    _sample.quat_valid = polaris_m1::decode_quat_values(frame.q, _sample.quat);
    _sample.acc_valid  = true;
    _sample.gyro_valid = true;
    polaris_m1::scale_axis(frame.accel, _sample.accel,
                           polaris_m1::ACC_MPS2_PER_LSB);
    polaris_m1::scale_axis(frame.gyro, _sample.gyro,
                           polaris_m1::GYRO_RADPS_PER_LSB);
}

status_t polaris_m1_uart_t::init()
{
    _ring_head   = 0U;
    _ring_tail   = 0U;
    _frame_len   = 0U;
    _fresh       = false;
    _rx_overflow = 0U;
    _crc_error   = 0U;

    _uart.add_rx_event_callback(
        [this](uint8_t *data, const uint16_t size, BaseType_t &woken) -> bool
        { return rx_isr(data, size, woken); },
        reinterpret_cast<uint32_t>(this));

    return PYRO_OK;
}

status_t polaris_m1_uart_t::send_command(const uint8_t payload[8])
{
    uint8_t frame[UART_CMD_FRAME]{};
    build_uart_frame(payload, frame);
    return _uart.write(frame, static_cast<uint16_t>(sizeof(frame)),
                       cmd_timeout_ms);
}

__attribute__((section(".itcm_text"))) bool
polaris_m1_uart_t::rx_isr(const uint8_t *data, const uint16_t size,
                          BaseType_t & /*woken*/)
{
    for (uint16_t i = 0U; i < size; ++i)
    {
        const uint16_t next =
            static_cast<uint16_t>((_ring_tail + 1U) & (RING_SIZE - 1U));
        if (next == _ring_head)
        {
            ++_rx_overflow;
            return true; /* 满则丢弃其余字节，保留已有数据 */
        }
        _ring[_ring_tail] = data[i];
        _ring_tail        = next;
    }
    return true;
}

bool polaris_m1_uart_t::poll(polaris_m1_sample_t &sample)
{
    while (_ring_head != _ring_tail)
    {
        const uint8_t byte = _ring[_ring_head];
        _ring_head =
            static_cast<uint16_t>((_ring_head + 1U) & (RING_SIZE - 1U));
        if (_frame_len < FRAME_CAPACITY)
        {
            _frame[_frame_len++] = byte;
        }
        else
        {
            _frame_len = 0U;
            ++_rx_overflow;
        }
        parse();
    }

    if (!_fresh)
        return false;
    sample = _sample;
    _fresh = false;
    return true;
}

void polaris_m1_uart_t::drop_front(const uint16_t count)
{
    if (count >= _frame_len)
    {
        _frame_len = 0U;
        return;
    }
    std::memmove(_frame, _frame + count, _frame_len - count);
    _frame_len = static_cast<uint16_t>(_frame_len - count);
}

void polaris_m1_uart_t::parse()
{
    for (;;)
    {
        if (_frame_len < 2U)
            return;

        uint16_t start = 0U;
        while (start + 1U < _frame_len &&
               !(_frame[start] == SYNC0 &&
                 _frame[start + 1U] == SYNC1))
            ++start;
        if (start > 0U)
        {
            drop_front(start);
            if (_frame_len < 2U)
                return;
        }

        if (_frame[0] != SYNC0 ||
            _frame[1] != SYNC1)
        {
            /* 只有末尾一个字节可能是下一帧的 A5，其余丢弃。 */
            drop_front(static_cast<uint16_t>(_frame_len - 1U));
            return;
        }
        if (_frame_len < 4U)
            return;

        const uint16_t payload_len = read_u16_le(&_frame[2]);
        if (payload_len != UART_MEAS_PAYLOAD &&
            payload_len != UART_RESP_PAYLOAD)
        {
            drop_front(1U);
            continue;
        }

        const uint16_t total = static_cast<uint16_t>(
            UART_OVERHEAD + payload_len);
        if (total > FRAME_CAPACITY)
        {
            drop_front(1U);
            continue;
        }
        if (_frame_len < total)
            return; /* 半帧，等后续字节 */

        if (verify_crc16_check_sum(_frame, total) == 0U)
        {
            ++_crc_error;
            drop_front(1U);
            continue;
        }

        if (payload_len == UART_MEAS_PAYLOAD)
        {
            decode_payload(&_frame[4]);
            _sample.tick = static_cast<uint32_t>(xTaskGetTickCount());
            _fresh        = true;
        }
        else if (payload_len == UART_RESP_PAYLOAD)
        {
            const uint8_t next =
                static_cast<uint8_t>((_resp_head + 1U) % RESPONSE_QUEUE_SIZE);
            if (next != _resp_tail)
            {
                polaris_m1_response_t &response = _responses[_resp_head];
                response.tick = static_cast<uint32_t>(xTaskGetTickCount());
                response.code = _frame[4];
                for (uint8_t i = 0U; i < 8U; ++i)
                    response.payload[i] = _frame[4U + i];
                _resp_head = next;
            }
        }
        drop_front(total);
    }
}

bool polaris_m1_uart_t::poll_response(polaris_m1_response_t &response)
{
    if (_resp_tail == _resp_head)
        return false;

    response   = _responses[_resp_tail];
    _resp_tail = static_cast<uint8_t>((_resp_tail + 1U) % RESPONSE_QUEUE_SIZE);
    return true;
}

} // namespace pyro
