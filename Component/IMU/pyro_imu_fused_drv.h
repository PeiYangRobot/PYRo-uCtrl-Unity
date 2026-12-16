#ifndef PYRO_IMU_FUSED_DRV_H
#define PYRO_IMU_FUSED_DRV_H

#include <cstdint>

#include "pyro_core_def.h"
#include "pyro_imu_runtime_config.h"

/**
 * @brief 融合类 IMU 抽象基类：模块内部已完成姿态融合。
 *
 * 派生类负责总线、协议、单位换算、安装方向映射与坐标系统一；INS 只做
 * 欧拉角、导航系向量、去重力和快照缓存，不再运行 ins_attitude_t。
 *
 * 与原始类 imu_raw_drv 一样，read()/read_imu_data() 只允许同一任务
 * 调用（生产者即消费者），返回值 false 表示本拍没有新数据。
 */
class imu_fused_drv
{
  public:
    /**
     * @brief 融合类 IMU 的一拍快照。
     *
     * 数据约定（驱动负责保证，INS 直接使用）：
     *   · quat      ：机体系（安装系）→ 导航系，[w, x, y, z]，已归一化；
     *   · accel_b   ：机体系，m/s²，含重力；
     *   · gyro_b    ：机体系，rad/s，模块内部已扣零偏；
     *   · tick      ：与 xTaskGetTickCount() 同基准的毫秒时间戳；
     *   · 任一 valid 为 false 时，对应字段不可用（模块上电/断流复位期间）。
     */
    struct data_t
    {
        uint32_t tick{0U};
        uint16_t seq{0U};
        bool quat_valid{false};
        float quat[4]{1.0f, 0.0f, 0.0f, 0.0f};
        bool acc_valid{false};
        float accel_b[3]{};
        bool gyro_valid{false};
        float gyro_b[3]{};
    };

    virtual ~imu_fused_drv() = default;

    /** @brief 初始化模块（含配置下发）；返回 false 表示不可用。 */
    virtual bool init() = 0;

    /** @brief 非阻塞读取一拍；有新数据返回 true。 */
    virtual bool read() = 0;

    /** @brief 最近一拍的快照；read() 返回 false 时内容保持上一拍。 */
    virtual data_t &read_imu_data() = 0;

    /**
     * @brief 请求型模块立即拉取一帧（被动/按需模式）。
     *
     * 连续输出型模块（默认实现）返回 PYRO_NOT_FOUND，表示没有“请求”语义。
     * 上层通过 ins_drv_t::request() 调用，不需要接触具体驱动。
     */
    virtual pyro::status_t request(uint8_t mask)
    {
        (void)mask;
        return pyro::PYRO_NOT_FOUND;
    }

    /**
     * @brief 运行中配置。连续输出型模块默认不支持，返回 PYRO_NOT_FOUND。
     *
     * 支持动态配置的派生类覆盖对应方法或 apply_config()；
     * 不支持的模块保持基类默认值。
     */
    virtual pyro::status_t apply_config(const imu_runtime_config_t &config)
    {
        (void)config;
        return pyro::PYRO_NOT_FOUND;
    }

    virtual pyro::status_t set_passive(const bool passive)
    {
        (void)passive;
        return pyro::PYRO_NOT_FOUND;
    }

    virtual pyro::status_t set_rate(const uint16_t rate_hz)
    {
        (void)rate_hz;
        return pyro::PYRO_NOT_FOUND;
    }

    virtual pyro::status_t set_direction(const uint8_t direction)
    {
        (void)direction;
        return pyro::PYRO_NOT_FOUND;
    }

    virtual pyro::status_t set_active_mask(const uint8_t active_mask)
    {
        (void)active_mask;
        return pyro::PYRO_NOT_FOUND;
    }

    /** @brief 取一条配置指令应答；不支持的模块返回 false。 */
    virtual bool poll_config_response(imu_config_response_t &response)
    {
        (void)response;
        return false;
    }
};

/** @brief 请求型融合 IMU 的数据通道掩码（与具体厂商无关）。 */
namespace imu_request
{
constexpr uint8_t CHANNEL_ATTITUDE = 0x01U;
constexpr uint8_t CHANNEL_ACCEL    = 0x02U;
constexpr uint8_t CHANNEL_GYRO     = 0x04U;
constexpr uint8_t CHANNEL_ALL      = 0x07U;
} // namespace imu_request

#endif // PYRO_IMU_FUSED_DRV_H
