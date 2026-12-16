#ifndef PYRO_IMU_MOUNT_H
#define PYRO_IMU_MOUNT_H

#include <cstdint>

namespace pyro
{

/**
 * @brief 一组安装方向：每个机体轴用带符号的一基序号表示"取器件系哪个分量"。
 *
 * 例如 {3, 1, 2} 表示 X_inst = +Z_dev、Y_inst = +X_dev、Z_inst = +Y_dev。
 * 24 项覆盖立方体的全部右手姿态，det 均为 +1，因此矢量（加速度）与
 * 轴矢量（角速度）使用同一张表即可。
 */
struct imu_mount_axes_t
{
    int8_t axis[3];
};

/* PolarisM1 手册 5.3 节的 24 向表；1..8 与原始类 IMU 的 8 向表逐项一致。 */
inline constexpr imu_mount_axes_t imu_mount_axes[24] = {
    {{1, 2, 3}},   // 1  平放正面朝上，默认基准
    {{2, -1, 3}},  // 2  平放正面朝上，绕 Z 90°
    {{-1, -2, 3}}, // 3  平放正面朝上，绕 Z 180°
    {{-2, 1, 3}},  // 4  平放正面朝上，绕 Z 270°
    {{1, -2, -3}}, // 5  平放反面朝上，+X 朝前
    {{-2, -1, -3}},// 6  平放反面朝上，-Y 朝前
    {{-1, 2, -3}}, // 7  平放反面朝上，-X 朝前
    {{2, 1, -3}},  // 8  平放反面朝上，+Y 朝前
    {{3, 1, 2}},   // 9  前立，正面朝 +X
    {{3, 2, -1}},  // 10 前立，-X_dev 朝上
    {{3, -1, -2}}, // 11 前立，-Y_dev 朝上
    {{3, -2, 1}},  // 12 前立，+X_dev 朝上
    {{-3, -1, 2}}, // 13 后立，正面朝 -X
    {{-3, -2, -1}},// 14 后立，-X_dev 朝上
    {{-3, 1, -2}}, // 15 后立，-Y_dev 朝上
    {{-3, 2, 1}},  // 16 后立，+X_dev 朝上
    {{-1, 3, 2}},  // 17 左立，正面朝 +Y
    {{-2, 3, -1}}, // 18 左立，-X_dev 朝上
    {{1, 3, -2}},  // 19 左立，-Y_dev 朝上
    {{2, 3, 1}},   // 20 左立，+X_dev 朝上
    {{1, -3, 2}},  // 21 右立，正面朝 -Y
    {{2, -3, -1}}, // 22 右立，-X_dev 朝上
    {{-1, -3, -2}},// 23 右立，-Y_dev 朝上
    {{-2, -3, 1}}, // 24 右立，+X_dev 朝上
};

/** @brief direction 是否落在 24 向表内。 */
constexpr bool valid_imu_mount(const uint8_t direction)
{
    return direction >= 1U && direction <= 24U;
}

/** @brief 器件系三分量按 direction 映射为机体系三分量。 */
inline void imu_mount_to_body(const uint8_t direction, const float in[3],
                              float out[3])
{
    const imu_mount_axes_t &mount = imu_mount_axes[direction - 1U];
    for (uint8_t i = 0U; i < 3U; ++i)
    {
        const int8_t axis = mount.axis[i];
        const uint8_t index =
            static_cast<uint8_t>(axis > 0 ? axis : -axis) - 1U;
        out[i] = (axis > 0 ? 1.0f : -1.0f) * in[index];
    }
}

} // namespace pyro

#endif // PYRO_IMU_MOUNT_H
