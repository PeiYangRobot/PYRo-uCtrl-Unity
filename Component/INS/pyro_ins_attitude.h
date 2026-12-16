#ifndef PYRO_INS_ATTITUDE_H
#define PYRO_INS_ATTITUDE_H

#include <array>
#include <cstdint>

#include "pyro_algo_vqf_eskf.h"

namespace pyro
{

/**
 * @brief 原始类 IMU 的姿态融合内核：VQF + 误差状态 ESKF。
 *
 * 输入为器件系 acc/gyro 样本流，输出为机体系→导航系四元数及派生量。
 * 安装方向只支持 8 向（与原始类模块一致），在滤波输出端映射。
 * 不持有任务、不访问硬件，由 ins_drv_t 独占调用。
 */
class ins_attitude_t
{
  public:
    enum class direction_t : uint8_t
    {
        DIRECT_1 = 1,
        DIRECT_2 = 2,
        DIRECT_3 = 3,
        DIRECT_4 = 4,
        DIRECT_5 = 5,
        DIRECT_6 = 6,
        DIRECT_7 = 7,
        DIRECT_8 = 8
    };

    using vector_t     = std::array<float, 3>;
    using quaternion_t = std::array<float, 4>;

    struct output_t
    {
        quaternion_t quat{};   // [w, x, y, z]，机体系到导航系。
        vector_t angles_rad{}; // [横滚, 俯仰, 航向]。
        vector_t gyro_b{}, gyro_n{};
        vector_t accel_b{}, accel_n{};
        vector_t linear_b{}, linear_n{};
    };

    struct update_t
    {
        uint16_t consumed_acc  = 0U;
        uint16_t consumed_gyro = 0U;
        bool updated_acc       = false;
        bool updated_gyro      = false;
        bool output_ready      = false;
    };

    /** @brief 用四元数与机体系 acc/gyro 填充完整输出（欧拉角、导航系、去重力）。 */
    static void fill_output(const quaternion_t &quat, const vector_t &accel_b,
                            const vector_t &gyro_b, float gravity,
                            output_t &out);

    /** @brief ZYX 内旋欧拉角，返回 [roll, pitch, yaw]，单位 rad。 */
    static vector_t euler_angles(const quaternion_t &q);

    /** @brief 四元数对应的航向角，单位 rad。 */
    static float yaw_angle(const quaternion_t &q);

    static bool valid_direction(direction_t direction);
    status_t init(direction_t direction, float gravity, float max_sample_gap_s);
    status_t reset();
    // 驱动按消费量释放样本；output_ready 时输出本拍结果。
    status_t update(const imu_raw_data_t &data, output_t &output, update_t &step);

  private:
    vqf_eskf_t _filter;
    std::array<int8_t, 3> _mount_axes{};
    quaternion_t _mount_inverse{};
    quaternion_t _heading_correction{};
    vector_t _acc{}, _gyro{};
    float _gravity        = 9.80665f;
    float _last_yaw       = 0.0f;
    bool _heading_set     = false;
    bool _acc_seen        = false;
    bool _gyro_seen       = false;
};

} // namespace pyro

#endif // PYRO_INS_ATTITUDE_H
