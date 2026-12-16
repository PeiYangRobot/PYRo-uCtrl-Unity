#ifndef PYRO_INS_DRV_H
#define PYRO_INS_DRV_H

#include "pyro_imu_fused_drv.h"
#include "pyro_imu_raw_drv.h"
#include "pyro_ins_attitude.h"
#include "pyro_task.h"

/**
 * @brief INS 配置（两类 IMU 共用）。
 *
 * direct / max_sample_gap_s 只对原始类生效：原始 IMU 输出器件系样本流，
 * INS 在输出端按 direct（1..8）映射，并按 max_sample_gap_s 判断时间断裂。
 * 融合类模块（PolarisM1 等）完全忽略这两项：PolarisM1 的安装方向只由
 * polaris_m1_config_t::direct（1..24）决定，本结构体里的 direct 不会被读取。
 *
 * zero_heading 只对融合类生效；g_norm / stale_ms 两类共用。
 */
struct ins_config_t
{
    using imu_direct_t = pyro::ins_attitude_t::direction_t;

    /* --- 原始类专用 --- */
    imu_direct_t direct    = imu_direct_t::DIRECT_1;
    float max_sample_gap_s = 0.02f;

    /* --- 公共 --- */
    float g_norm = 9.80665f;   /* 去重力的重力模长，m/s² */
    bool zero_heading = true;  /* 融合类：把首次有效航向置零；原始类由滤波器内部完成 */
    uint32_t stale_ms = 20U;   /* 超过该时间没有新数据就判定失效 */
};

namespace pyro
{

/**
 * @brief INS 服务：接收原始类或融合类 IMU，统一包装成对上层一致的姿态/向量输出。
 *
 * 不再是单例。板级按需创建多个实例（例如云台一个、底盘一个），每个实例
 * 拥有自己的 1 kHz 任务与快照；上层通过依赖注入拿到 ins_drv_t*。
 *
 * 两条输入路径：
 *   · init(imu_raw_drv &, ...)   → ins_attitude_t 融合 acc/gyro；
 *   · init(imu_fused_drv &, ...) → 模块自带姿态，本类只做包装。
 *
 * 数据未就绪或过期时，get_* 返回 PYRO_NOT_FOUND，出参保持原值。
 */
class ins_drv_t
{
  public:
    // task_name 必须是静态生命周期字符串（FreeRTOS 只保存指针），多实例请取不同名字。
    explicit ins_drv_t(const char *task_name = "ins_task");
    ins_drv_t(const ins_drv_t &)            = delete;
    ins_drv_t &operator=(const ins_drv_t &) = delete;

    // imu 的生命周期须覆盖 INS 任务。
    status_t init(imu_raw_drv &imu, const ins_config_t &config);
    // 融合类：忽略 config.direct / max_sample_gap_s；方向由 IMU 驱动配置决定。
    status_t init(imu_fused_drv &imu, const ins_config_t &config);

    /**
     * @brief 请求型融合 IMU 立即拉取一帧（被动/按需模式）。
     *
     * 原始类、连续输出型融合类返回 PYRO_NOT_FOUND，表示没有“请求”语义。
     * 上层模块只需要 ins_drv_t*，不需要接触具体 IMU 驱动。
     */
    status_t request(uint8_t mask = imu_request::CHANNEL_ALL);

    /**
     * @brief 运行中配置底层 IMU；不支持配置的 IMU 返回 PYRO_NOT_FOUND。
     *
     * 应用层只通过 ins_drv_t 操作，不需要接触 imu_raw_drv / imu_fused_drv
     * 的具体实现。只应用 config 中 set_xxx 置位的字段。
     */
    status_t apply_config(const imu_runtime_config_t &config);
    status_t set_passive(bool passive);
    status_t set_rate(uint16_t rate_hz);
    status_t set_direction(uint8_t direction);
    status_t set_active_mask(uint8_t active_mask);

    /** @brief 取一条底层 IMU 的配置指令应答；不支持时返回 false。 */
    bool poll_config_response(imu_config_response_t &response);

    // 姿态角按航向、俯仰、横滚输出；角速度分别对应 Z、Y、X。
    status_t get_angles_b(float *yaw, float *pitch, float *roll);
    status_t get_angles_n(float *yaw, float *pitch, float *roll);
    status_t get_rads_b(float *rad_yaw, float *rad_pitch, float *rad_roll);
    status_t get_rads_n(float *rad_yaw, float *rad_pitch, float *rad_roll);
    status_t get_gyro_b(float *g_yaw, float *g_pitch, float *g_roll);
    status_t get_gyro_n(float *g_yaw, float *g_pitch, float *g_roll);
    status_t get_accel_b(float *accel_x, float *accel_y, float *accel_z);
    status_t get_accel_n(float *accel_x, float *accel_y, float *accel_z);
    status_t get_accel_without_g_b(float *a_x, float *a_y, float *a_z);
    status_t get_accel_without_g_n(float *a_x, float *a_y, float *a_z);
    status_t get_quaternion(float *q0, float *q1, float *q2, float *q3);

  private:
    using output_t     = ins_attitude_t::output_t;
    using vector_t     = ins_attitude_t::vector_t;
    using quaternion_t = ins_attitude_t::quaternion_t;

    enum class source_t : uint8_t
    {
        NONE,
        RAW,
        FUSED
    };

    class ins_task_t final : public task_base_t
    {
      public:
        ins_task_t(ins_drv_t &owner, const char *name)
            : task_base_t(name, 0, 1024, priority_t::BELOW_NORMAL),
              _owner(owner)
        {
        }

        bool active() const { return _loop_task_handle != nullptr; }

      private:
        // task_base_t::start() 同步执行此回调，硬件初始化留在循环任务内。
        status_t init() override { return PYRO_OK; }
        void run_loop() override { _owner.run_task(); }

        ins_drv_t &_owner;
    };

    struct stream_time_t
    {
        uint32_t tick = 0U;
        bool seen     = false;
    };

    struct snapshot_t
    {
        output_t attitude{};
        uint32_t acc_tick  = 0U;
        uint32_t gyro_tick = 0U;
        bool valid         = false;
    };

    status_t start(const ins_config_t &config);
    void run_task();
    void update();
    void update_raw();
    void update_fused();
    void publish(const snapshot_t &next);
    void invalidate();
    void reset_raw();
    void reset_fused();
    bool copy_snapshot(snapshot_t &result) const;
    status_t get_vector(vector_t output_t::*field, float *x, float *y, float *z,
                        float scale = 1.0f, bool reverse = false) const;

    ins_task_t _task;
    source_t _source{source_t::NONE};
    imu_raw_drv *_raw{nullptr};
    imu_fused_drv *_fused{nullptr};
    ins_config_t _config{};
    ins_attitude_t _attitude;

    stream_time_t _acc_time{}, _gyro_time{};
    snapshot_t _snapshot{};

    uint32_t _fused_tick{0U};
    bool _fused_seen{false};
    bool _heading_set{false};
    float _last_yaw{0.0f};
    quaternion_t _heading_correction{1.0f, 0.0f, 0.0f, 0.0f};
};

} // namespace pyro

#endif // PYRO_INS_DRV_H
