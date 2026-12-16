#ifndef POLARIS_M1_UART_H
#define POLARIS_M1_UART_H

#include <cstdint>

#include "pyro_polaris_m1_link.h"
#include "pyro_uart_drv.h"

namespace pyro
{

/**
 * @brief UART 链路：921600 8N1，28B 测量帧 / 14B 指令帧。
 *
 * 中断回调只把字节搬进 SPSC 环形缓冲，CRC 与组帧在 poll()（任务上下文）
 * 完成；端口由 init() 重置为 921600 8N1，需独占。
 */
class polaris_m1_uart_t final : public polaris_m1_link_t
{
  public:
    explicit polaris_m1_uart_t(uart_drv_t &uart);

    status_t init() override;
    status_t send_command(const uint8_t payload[8]) override;
    bool poll(polaris_m1_sample_t &sample) override;
    bool poll_response(polaris_m1_response_t &response) override;

  private:
    static constexpr uint16_t RING_SIZE      = 512U; // 2 的幂
    static constexpr uint16_t FRAME_CAPACITY = 64U;
    static constexpr uint8_t RESPONSE_QUEUE_SIZE = 8U;

    /* UART 载荷布局与解析只在本链路内使用。 */
    void decode_payload(const uint8_t *payload);
    bool rx_isr(const uint8_t *data, uint16_t size, BaseType_t &woken);
    void parse();
    void drop_front(uint16_t count);

    uart_drv_t &_uart;

    /* SPSC 环形缓冲：ISR 只写 tail，任务只写 head。缓冲区本身用 volatile，
     * 保证"先写数据、后动索引"的可见顺序（单核 Cortex-M，无需互斥）。 */
    volatile uint8_t _ring[RING_SIZE]{};
    volatile uint16_t _ring_head{0U}; /* 只由任务写 */
    volatile uint16_t _ring_tail{0U}; /* 只由 ISR 写 */
    volatile uint32_t _rx_overflow{0U};

    uint8_t _frame[FRAME_CAPACITY]{};
    uint16_t _frame_len{0U};
    uint32_t _crc_error{0U};

    bool _fresh{false};

    polaris_m1_response_t _responses[RESPONSE_QUEUE_SIZE]{};
    volatile uint8_t _resp_head{0U};
    volatile uint8_t _resp_tail{0U};
};

} // namespace pyro

#endif // POLARIS_M1_UART_H
