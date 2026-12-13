#ifndef POLARIS_M1_LINK_H
#define POLARIS_M1_LINK_H

#include <cstdint>

#include "pyro_core_def.h"
#include "pyro_polaris_m1_protocol.h"

/**
 * @file pyro_polaris_m1_link.h
 * @brief PolarisM1 链路层抽象与统一样本类型。
 *
 * 本层只负责“字节流 ↔ 测量值”：
 *   · CAN / UART 的帧格式、组帧、CRC、接收缓冲由各适配类实现；
 *   · 输出 polaris_m1_sample_t（安装系四元数 + 器件系 acc/gyro）。
 *
 * 本层不负责安装方向映射（Component 的 polaris_m1_drv_t 做），也不运行姿态
 * 融合（模块内部已完成）。基类不依赖任何总线头文件，Component 只需包含本文件。
 */

namespace pyro {

/** @brief 链路层输出的测量记录：协议解码结果 + 接收时间戳。 */
using polaris_m1_sample_t = polaris_m1::measurement_t;

/** @brief 配置指令的 8 B 应答（0x81/0x82/0x83）。 */
struct polaris_m1_response_t {
    uint32_t tick{0U};
    uint8_t code{0U};
    uint8_t payload[8]{};
};

/** @brief PolarisM1 链路层抽象：CAN / UART 各实现一份。 */
class polaris_m1_link_t {
  public:
    virtual ~polaris_m1_link_t() = default;

    /** @brief 注册接收资源并启动链路；失败返回错误码。 */
    virtual status_t init() = 0;

    /** @brief 下发 8B 指令载荷（帧/CRC/ID 由具体链路封装）。 */
    virtual status_t send_command(const uint8_t payload[8]) = 0;

    /** @brief 非阻塞取最新一帧；无新数据返回 false。 */
    virtual bool poll(polaris_m1_sample_t &sample) = 0;

    /** @brief 非阻塞取一条配置应答；无应答返回 false。 */
    virtual bool poll_response(polaris_m1_response_t &response) {
        (void)response;
        return false;
    }

    /** @brief 主动上报是否支持通道掩码（仅 CAN）。 */
    virtual bool supports_active_mask() const { return false; }

  protected:
    /* 两条链路共用的“最近一帧”：各 poll() 填充后拷给出参。 */
    polaris_m1_sample_t _sample{};
};

} // namespace pyro

#endif // POLARIS_M1_LINK_H
