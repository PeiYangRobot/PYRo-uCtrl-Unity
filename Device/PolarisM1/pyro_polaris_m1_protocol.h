#ifndef POLARIS_M1_PROTOCOL_H
#define POLARIS_M1_PROTOCOL_H

#include <cmath>
#include <cstdint>

/**
 * @file pyro_polaris_m1_protocol.h
 * @brief PolarisM1 协议公共部分：常量、measurement_t、四元数归一化、指令构造。
 *
 * 本文件只放 CAN/UART 共用的协议内容，不访问总线、不持有状态。CAN/UART 各自的
 * 帧布局、组帧与解码在 pyro_polaris_m1_can.cpp / pyro_polaris_m1_uart.cpp 的链路类内；
 * IMU 语义（安装方向、有效性）在 Component/IMU/PolarisM1/pyro_polaris_m1_drv.cpp。
 */

namespace pyro
{
namespace polaris_m1
{

/* ============================ 协议常量 ============================
 * 手册：IMU 模块通信对接用户手册（协议 v1）。
 * 这里只保留 CAN/UART 共用的部分：指令 id、通道掩码、物理量换算。
 * CAN 的 ID 布局在 pyro_polaris_m1_can.cpp，UART 的帧格式在
 * pyro_polaris_m1_uart.cpp。
 * ================================================================= */

constexpr uint16_t MAX_RATE_HZ = 1000U;

/* 手册 2.1 节换算：四元数 /32767，加速度 ±4 g，角速度 ±2000 °/s。 */
constexpr float ACC_MPS2_PER_LSB = 4.0f * 9.80665f / 32767.0f;
constexpr float GYRO_RADPS_PER_LSB =
    (2000.0f / 32767.0f) * (3.14159265358979323846f / 180.0f);

/* 指令 id（载荷 B0）。 */
constexpr uint8_t CMD_MODE       = 0x01U;
constexpr uint8_t CMD_DIRECTION  = 0x02U;
constexpr uint8_t CMD_REQUEST    = 0x03U;
constexpr uint8_t RESP_MODE      = 0x81U;
constexpr uint8_t RESP_DIRECTION = 0x82U;
constexpr uint8_t RESP_BAD_MASK  = 0x83U;

constexpr uint8_t CHAN_QUAT = 0x01U;
constexpr uint8_t CHAN_ACC  = 0x02U;
constexpr uint8_t CHAN_GYRO = 0x04U;
constexpr uint8_t CHAN_ALL  = CHAN_QUAT | CHAN_ACC | CHAN_GYRO;

#if defined(__BYTE_ORDER__) && (__BYTE_ORDER__ != __ORDER_LITTLE_ENDIAN__)
#error "PolarisM1 protocol requires a little-endian target"
#endif

/** @brief 一帧测量（安装系四元数 + 器件系加速度/角速度，均为物理单位）。 */
struct measurement_t
{
    uint32_t tick{0U}; // 链路层填写的接收时间戳；协议解码函数不修改
    uint16_t seq{0U};
    bool quat_valid{false};
    float quat[4]{1.0f, 0.0f, 0.0f, 0.0f};
    bool acc_valid{false};
    float accel[3]{};
    bool gyro_valid{false};
    float gyro[3]{};
};

/** @brief 解码四元数原码 [w,x,y,z]（与帧来源无关）。 */
inline bool decode_quat_values(const int16_t raw[4], float quat[4])
{
    const int16_t w = raw[0];
    const int16_t x = raw[1];
    const int16_t y = raw[2];
    const int16_t z = raw[3];
    if (w == 0 && x == 0 && y == 0 && z == 0) {
        quat[0] = 1.0f;
        quat[1] = 0.0f;
        quat[2] = 0.0f;
        quat[3] = 0.0f;
        return false;
    }

    float q[4];
    q[0] = static_cast<float>(w) / 32767.0f;
    q[1] = static_cast<float>(x) / 32767.0f;
    q[2] = static_cast<float>(y) / 32767.0f;
    q[3] = static_cast<float>(z) / 32767.0f;
    const float norm = std::sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] +
                                 q[3] * q[3]);
    if (!(norm > 0.0f) || !std::isfinite(norm)) {
        quat[0] = 1.0f;
        quat[1] = 0.0f;
        quat[2] = 0.0f;
        quat[3] = 0.0f;
        return false;
    }
    const float inv = 1.0f / norm;
    for (uint8_t i = 0U; i < 4U; ++i)
        quat[i] = q[i] * inv;
    return true;
}

/** @brief 三轴原码 → 物理量。 */
inline void scale_axis(const int16_t raw[3], float out[3], const float scale) {
    for (uint8_t i = 0U; i < 3U; ++i)
        out[i] = static_cast<float>(raw[i]) * scale;
}

/* ---------------------------- 指令构造 ---------------------------- */

/** @brief 0x01 主被动模式/频率；active_mask 仅 CAN 使用，UART 填 0。 */
inline void make_mode_cmd(uint8_t cmd[8], const uint8_t mode,
                          const uint16_t rate_hz, const uint8_t active_mask) {
    cmd[0] = CMD_MODE;
    cmd[1] = mode;
    cmd[2] = static_cast<uint8_t>(rate_hz & 0xFFU);
    cmd[3] = static_cast<uint8_t>((rate_hz >> 8U) & 0xFFU);
    cmd[4] = active_mask;
    cmd[5] = 0U;
    cmd[6] = 0U;
    cmd[7] = 0U;
}

/** @brief 0x02 安装方向（1..24）。 */
inline void make_direction_cmd(uint8_t cmd[8], const uint8_t direction) {
    cmd[0] = CMD_DIRECTION;
    cmd[1] = direction;
    for (uint8_t i = 2U; i < 8U; ++i)
        cmd[i] = 0U;
}

/** @brief 0x03 请求测量；mask 仅 CAN 使用，UART 忽略。 */
inline void make_request_cmd(uint8_t cmd[8], const uint8_t mask) {
    cmd[0] = CMD_REQUEST;
    cmd[1] = mask;
    for (uint8_t i = 2U; i < 8U; ++i)
        cmd[i] = 0U;
}

} // namespace polaris_m1
} // namespace pyro

#endif // POLARIS_M1_PROTOCOL_H
