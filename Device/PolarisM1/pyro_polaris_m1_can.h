#ifndef POLARIS_M1_CAN_H
#define POLARIS_M1_CAN_H

#include <array>
#include <cstdint>

#include "pyro_polaris_m1_link.h"
#include "pyro_polaris_m1_protocol.h"
#include "pyro_can_drv.h"

namespace pyro
{

/**
 * @brief CAN 链路：base+0/1/2 三帧 + base+9 应答帧。
 *
 * 测量帧由 CAN 中断写入 can_msg_buffer_t，poll() 在任务上下文组帧。
 * base+1 / base+2 共用 seq；acc/gyro 时间戳相差超过 5 ms 时较旧一路作废，
 * 单路断流超过 20 ms 也作废。
 */
class polaris_m1_can_t final : public polaris_m1_link_t
{
  public:
    static constexpr uint8_t DEFAULT_NODE_ID = 1U;

    explicit polaris_m1_can_t(
        can_drv_t &can, uint8_t node_id = DEFAULT_NODE_ID);

    status_t init() override;
    status_t send_command(const uint8_t payload[8]) override;
    bool poll(polaris_m1_sample_t &sample) override;
    bool poll_response(polaris_m1_response_t &response) override;
    bool supports_active_mask() const override { return true; }

  private:
    /* CAN 帧布局与解析只在本链路内使用，不对其它层暴露。 */
    bool decode_quat(const uint8_t raw[8]);
    void decode_axis(const uint8_t raw[8], float out[3], float scale);
    void capture_response();

    static constexpr uint8_t RESPONSE_QUEUE_SIZE = 8U;

    can_drv_t &_can;
    uint32_t _base_id;
    can_msg_buffer_t _quat_buffer;
    can_msg_buffer_t _acc_buffer;
    can_msg_buffer_t _gyro_buffer;
    can_msg_buffer_t _resp_buffer;

    polaris_m1_response_t _responses[RESPONSE_QUEUE_SIZE]{};
    volatile uint8_t _resp_head{0U};
    volatile uint8_t _resp_tail{0U};

    uint32_t _quat_tick{0U};
    uint32_t _acc_tick{0U};
    uint32_t _gyro_tick{0U};
    bool _have_quat{false};
    bool _have_acc{false};
    bool _have_gyro{false};
};

} // namespace pyro

#endif // POLARIS_M1_CAN_H
