# IMU 组件：两类数据源

所有 IMU 硬件在 PYRo 里只归为两类，`ins_drv_t` 只接受这两类对象，不接触具体型号。

| 类别 | 基类 | 输出 | 姿态来源 | 示例 |
|---|---|---|---|---|
| 原始类 | `imu_raw_drv` | 加速度/角速度样本流（器件系） | INS 的 `ins_attitude_t`（VQF + ESKF） | BMI088 |
| 融合类 | `imu_fused_drv` | 四元数 + 机体系加速度/角速度 | 模块内部 | PolarisM1 |

## 1. 数据契约

### 原始类 `imu_raw_drv`

- `read_imu_data()` 暴露 `imu_raw_data_t`：两路 SPSC 样本流 `acc` / `gyro`，单位 m/s²、rad/s，全部为**器件坐标系**；
- 驱动负责总线、寄存器、量程/ODR、单位换算、零偏扣除，不负责姿态；
- 安装方向（1..8）由 INS 在输出端映射，配置项是 `ins_config_t::direct`；
- 消费语义：`acc.available()` / `gyro.available()` 取数量，处理完调用
  `assume_acc_point()` / `assume_gyro_point()` 归还；缓冲满时丢弃新样本。

### 融合类 `imu_fused_drv`

- `read_imu_data()` 暴露 `imu_fused_drv::data_t`：
  - `quat`：机体系（安装系）→ 导航系，`[w,x,y,z]`，已归一化；
  - `accel_b` / `gyro_b`：机体系，m/s² / rad/s（模块已扣零偏）；
  - `tick`：与 `xTaskGetTickCount()` 同基准的毫秒时间戳；
  - `quat_valid` / `acc_valid` / `gyro_valid`：模块上电或断流复位期间为 `false`；
- 驱动负责协议、单位换算、安装方向映射（PolarisM1 为 1..24）和坐标系统一；
- `read()` 非阻塞，返回 `false` 表示本拍没有新数据。

## 2. 安装方向

`pyro_imu_mount.h` 维护一张 24 向表（PolarisM1 手册 5.3）。原始类只使用 1..8 项，
与旧版 8 向表逐项一致；融合类驱动用同一张表把器件系加速度/角速度映射到机体系，
四元数本身由模块按 `direct` 输出。

注意：这里的 `direct` 是 `polaris_m1_config_t::direct`。融合类完全忽略
`ins_config_t::direct`（那个只服务原始类），所以同一个 `ins_config_t` 里的
方向字段对 PolarisM1 没有任何影响。

原始类的安装方向映射仍放在 INS 输出端，而不是 BMI088 驱动里：VQF/ESKF 的零偏
估计与限幅是按器件轴定义的，先滤波、后旋转可以保持既有标定和调参行为不变；
融合类模块已经在驱动内完成映射，INS 不再重复处理。

## 3. INS 多实例

`ins_drv_t` 不再是单例。板级创建静态实例，两类 IMU 共用同一个 `ins_config_t`：

```cpp
ins_config_t raw_cfg;
raw_cfg.direct = ins_config_t::imu_direct_t::DIRECT_1; // 仅原始类生效
static ins_drv_t raw_ins("ins_raw");
raw_ins.init(bmi088, raw_cfg);

// 融合类：direct / max_sample_gap_s 被忽略，方向在 polaris_m1_config_t
ins_config_t fused_cfg;
static ins_drv_t fused_ins("ins_fused");
fused_ins.init(polaris_m1, fused_cfg);
```

每个实例拥有自己的 1 kHz 任务和快照；上层通过 module deps 注入 `ins_drv_t *`，
不调用任何全局 getter。多个实例的 `get_*` API 完全一致。

运行中配置也统一走 INS：

```cpp
ins_drv_t *ins = ...;
ins->set_passive(true);
ins->set_rate(100U);
ins->set_direction(9U);
```

`imu_raw_drv` / `imu_fused_drv` 都提供 `apply_config()` / `set_passive()` /
`set_rate()` / `set_direction()` / `set_active_mask()` 虚接口；默认实现返回
`PYRO_NOT_FOUND`，不能动态配置的 IMU 不需要覆盖。应用层只依赖 `ins_drv_t`，
不需要在初始化之后接触具体 IMU 驱动。

一个 IMU 对象只能交给一个 INS 实例消费（样本流是单消费者语义）；需要两个
姿态源时，接两个 IMU 或两个 PolarisM1 模块。

## 4. PolarisM1

链路层（与 BMI088 在 `Device/` 的分工一致）：

- `Device/PolarisM1/pyro_polaris_m1_protocol.h`：共用常量、`measurement_t`、四元数归一化、指令构造；
- `Device/PolarisM1/pyro_polaris_m1_link.h/.cpp`：`polaris_m1_link_t` 抽象与 `polaris_m1_sample_t`；
- `Device/PolarisM1/pyro_polaris_m1_can.h/.cpp`：CAN ID 布局、接收缓冲、帧解码（类私有）；
- `Device/PolarisM1/pyro_polaris_m1_uart.h/.cpp`：UART 帧格式、组帧、ISR 环形缓冲、载荷解码（类私有）。

IMU 语义层：

- `Component/IMU/PolarisM1/pyro_polaris_m1_drv.h/.cpp`：实现 `imu_fused_drv`，
  负责配置下发、安装方向映射、有效性与 `imu_fused_drv::data_t` 填充；
  运行中可用 `apply_config()` / `set_passive()` / `set_rate()` / `set_direction()` 动态改配置；
- 连接示例：`Robot/Test_Robot/pyro_dual_imu_test.cpp`（随 `-DROBOT_ID=0` 构建）。

| 项目 | CAN | UART |
|---|---|---|
| 参数 | 1 Mbit/s，经典帧，DLC=8 | 921600 8N1 |
| 测量 | `base+0/1/2`，1 kHz 约 40.5% 负载 | 28 B 帧，1 kHz 约 30.4% 带宽 |
| 指令 | `base+8`，应答 `base+9` | `0xA5 0x5A` + CRC16 |
| base_id | `0x300 + (node_id & 0x1F) * 0x10` | — |

驱动在 `init()` 下发 0x01（模式/频率）与 0x02（安装方向），`send_config = false`
可跳过（模块默认主动 1000 Hz、DIRECT_1）。CAN 三帧中 `base+1/2` 共用 `seq`：
acc 与 gyro 时间戳相差超过 5 ms 时较旧的一路作废，单路断流超过 20 ms 也作废
（手册 3.2 的配对窗口）；`base+0` 无 `seq`，直接取最新值。UART 每帧自带全部
字段，无需配对。

**被动模式**（`passive = true`）：`init()` 下发 0x01 的 `mode = 1` 后，模块不再
主动上报；上层只持有 `ins_drv_t*`，在需要数据时调用 `request(mask)`，INS 会
转发给具体融合 IMU 并**立即**发送 0x03（不排队、不节流）：

```cpp
if (ins.request(imu_request::CHANNEL_ALL) == PYRO_OK)
{
    // 下一拍 get_* 取响应
}
```

- CAN：`mask` 复用 `req_mask`（bit0 四元数 / bit1 加速度 / bit2 角速度，
  `0` 等价全选），响应仍走 `base+0/1/2`；
- UART：`B1` 被忽略，固定回 28 B 整帧；
- 请求频率由应用层决定；`ins_config_t::stale_ms` 要覆盖请求周期，否则两次
  请求之间快照会被判为过期；
- `send_config = false` 时需由调用方保证模块已经处于被动模式。

原始类或“连续输出型”融合类没有请求语义，`request()` 返回 `PYRO_NOT_FOUND`。
主动模式下也可以调用（手册允许随时请求最新快照），但会额外产生请求帧，
通常只在被动模式使用。

## 5. 构建

`PYRo/CMakeLists.txt` 已包含：

```text
Component/IMU/pyro_imu_raw_drv.cpp
Component/IMU/BMI088/BMI088_driver.cpp
Component/IMU/PolarisM1/pyro_polaris_m1_drv.cpp

Device/PolarisM1/pyro_polaris_m1_can.cpp
Device/PolarisM1/pyro_polaris_m1_link.cpp
Device/PolarisM1/pyro_polaris_m1_uart.cpp
```

头文件目录：`Component/IMU`、`Component/IMU/BMI088`、`Component/IMU/PolarisM1`、
`Device/BMI088`、`Device/PolarisM1`。

## 6. TEST_ROBOT

`Robot/Test_Robot` 是只验证 IMU/INS 的最小目标，随 `-DROBOT_ID=0` 构建：

```powershell
cmake -S . -B build-test -G Ninja -DROBOT_ID=0
cmake --build build-test --parallel
```

入口与硬件假设见 `Robot/Test_Robot/README.md`。
