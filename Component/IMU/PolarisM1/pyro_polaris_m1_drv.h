#ifndef PYRO_POLARIS_M1_DRV_H
#define PYRO_POLARIS_M1_DRV_H

#include <atomic>
#include <cstdint>

#include "pyro_imu_fused_drv.h"
#include "pyro_mutex.h"
#include "pyro_polaris_m1_link.h"
#include "pyro_polaris_m1_protocol.h"

namespace pyro
{

/**
 * @brief PolarisM1 融合类 IMU 驱动配置（IMU 语义层）。
 *
 * rate_hz   ：主动模式的上报频率（0..1000）；被动模式忽略该字段，
 *             请求时机完全由应用层调用 request() 决定。
 * direct    ：安装方向 1..24，见手册 5.3；模块用该方向输出四元数，
 *             驱动用同一张表把器件系加速度/角速度映射到机体系。
 *             方向只由本字段决定，忽略 ins_config_t::direct（那个只服务原始类）。
 * passive   ：false = 主动连续上报，true = 被动请求应答（应用层调用 request()）。
 * active_mask：CAN 主动上报通道掩码（bit0 四元数 / bit1 加速度 / bit2 角速度）；
 *             UART 固定全反馈，忽略该字段。
 * send_config：init() 时是否下发 0x01/0x02 配置；模块默认值可用时设为 false。
 *
 * 链路参数（CAN node_id / UART 端口）属于 Device 层，在构造
 * polaris_m1_can_t / polaris_m1_uart_t 时给出。
 */
struct polaris_m1_config_t
{
    uint8_t direct{1U};
    uint16_t rate_hz{1000U};
    bool passive{false};
    uint8_t active_mask{polaris_m1::CHAN_ALL};
    bool send_config{true};
};

/**
 * @brief PolarisM1 融合类 IMU：四元数 + 机体系加速度/角速度。
 *
 * 链路层（CAN/UART 组帧、CRC、协议解析）在 Device/PolarisM1；本类只负责
 * IMU 语义：配置下发、安装方向映射、有效性与 imu_fused_drv::data_t 的填充。
 */
class polaris_m1_drv_t final : public imu_fused_drv
{
  public:
    polaris_m1_drv_t(polaris_m1_link_t &link, const polaris_m1_config_t &config);

    bool init() override;
    bool read() override;
    imu_fused_drv::data_t &read_imu_data() override { return _data; }

    /**
     * @brief 立即发送 0x03 请求（主动/被动模式都可用，仅任务上下文）。
     *
     * 被动模式下由上层通过 ins_drv_t::request() 调用；CAN 的 mask 复用
     * 0x03 的 req_mask（0 等价全选），UART 忽略该字段、固定回整帧。
     * 不排队、不节流。
     */
    status_t request(uint8_t mask) override;

    /** @brief 当前配置的副本（线程安全）。 */
    polaris_m1_config_t config() const;

    /**
     * @brief 通用运行中配置（imu_fused_drv 接口）。
     *
     * 只应用 imu_runtime_config_t 中 set_xxx 置位的字段，
     * 再转换成 PolarisM1 的配置下发。
     */
    status_t apply_config(const imu_runtime_config_t &config) override;

    /**
     * @brief 运行中应用一份完整配置。
     *
     * 只发送发生变化的 0x01（模式/频率/掩码）或 0x02（方向）命令；
     * 未变化时不重复下发。调用者必须处于任务上下文。
     * `send_config` 只影响 init()，运行中 apply_config() 总是按需下发。
     */
    status_t apply_config(const polaris_m1_config_t &config);

    /** @brief 运行中切换主动/被动模式。 */
    status_t set_passive(bool passive) override;

    /** @brief 运行中修改主动上报频率（0..1000 Hz）。 */
    status_t set_rate(uint16_t rate_hz) override;

    /** @brief 运行中修改 CAN 主动上报通道掩码（UART 忽略）。 */
    status_t set_active_mask(uint8_t active_mask) override;

    /** @brief 运行中修改安装方向（1..24）。 */
    status_t set_direction(uint8_t direct) override;

    /** @brief 取一条配置指令应答（0x81/0x82/0x83）。 */
    bool poll_config_response(imu_config_response_t &response) override;

  private:
    polaris_m1_link_t &_link;
    polaris_m1_config_t _config;
    imu_fused_drv::data_t _data{};
    std::atomic<uint8_t> _direct{1U};
    bool _ready{false};
    mutable mutex_t _config_lock;
};

} // namespace pyro

#endif // PYRO_POLARIS_M1_DRV_H
