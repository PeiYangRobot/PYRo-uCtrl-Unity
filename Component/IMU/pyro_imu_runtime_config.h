#ifndef PYRO_IMU_RUNTIME_CONFIG_H
#define PYRO_IMU_RUNTIME_CONFIG_H

#include <cstdint>

/**
 * @brief 与具体 IMU 型号无关的运行中配置。
 *
 * 每个字段都有对应的 set_xxx 标志；只应用被置位的字段。
 * 不支持运行中配置的 IMU 由基类默认实现返回 PYRO_NOT_FOUND。
 */
struct imu_runtime_config_t
{
    bool set_passive{false};
    bool passive{false};

    bool set_rate{false};
    uint16_t rate_hz{0U};

    bool set_direction{false};
    uint8_t direction{0U};

    bool set_active_mask{false};
    uint8_t active_mask{0U};
};

/** @brief 配置指令的一条应答（0x81/0x82/0x83）。 */
struct imu_config_response_t
{
    uint32_t tick{0U};
    uint8_t code{0U};
    uint8_t payload[8]{};
};

#endif // PYRO_IMU_RUNTIME_CONFIG_H
