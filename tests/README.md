# 正式主机回归

在模板根目录运行。需要桌面 GCC/G++、CMake 3.22+ 和 Ninja；不要使用 ARM 编译器。Windows 下先将编译器目录加入当前 PowerShell 的 PATH。

```powershell
$env:PATH = 'C:\msys64\ucrt64\bin;' + $env:PATH
cmake -S tests -B build/host-tests -G Ninja -DCMAKE_C_COMPILER=gcc -DCMAKE_CXX_COMPILER=g++
cmake --build build/host-tests
ctest --test-dir build/host-tests --output-on-failure
```

底盘回归编译真实 `chassis.c` 与 `control_task.c`，覆盖拨杆组合、底盘解算、编码器相对角跟随、陀螺仪阻尼，以及 `chassis_update()` 使用传入快照完成反馈、PID 和失能清零。

默认 55 个用例，不需要外部参考源码，不依赖 `tmp/` 或 `tools/imu_tests/`。

其中 `trajectory_limiter` 使用独立的整段解析解对照 72 组正反向三角形/梯形轨迹和抖动周期，并检查 20000 步随机在线改目标/限值时的速度、加速度与位移约束；另外覆盖运动中改到当前位置、制动越界后返回、降低速度/加速度上限、大坐标小步累积、跨段更新、非法参数及数值错误状态保持。详细边界见 [轨迹限制器说明](../doc/trajectory_limiter.md)。


CAN 接收回归同时注入 HAL 入队失败、FIFO 读取失败、丢失事件和 bus-off，检查三路诊断计数隔离、返回值/数据保持、计数回绕及恢复寄存器操作。四个底盘电机反馈只由 CAN3 更新，CAN1 / CAN2 的同 ID 帧不能串入；CAN3 拒绝异常类型、长度及 FD 格式反馈，并保留 64 字节接收缓冲边界覆盖。发送回归检查底盘走 CAN3、Yaw 走 CAN2；这些是主机桩验证，不代表实际总线压力或对端 ACK 验证。

| 覆盖 | 用例数 | 实现及边界 |
| --- | ---: | --- |
| 通信、控制、PID、诊断、轨迹及 IMU 故障 | 19 | 真实业务与硬件桩；IMU 故障测试注入解算器桩结果 |
| IMU 标定/存储流程 | 4 | VQF/EKF × 标定开关；真实 VQF、INS、BMI088、温控、记录层，EKF 与 Flash 硬件使用桩 |
| Flash 记录与 BSP | 2 | 损坏、模拟中断、ECC/IO、边界与失败处理；硬件使用桩 |
| EKF 姿态与矩阵数值 | 25 | 真实 EKF/卡尔曼/矩阵；21 个姿态场景与 4 个矩阵场景，含 10 分钟合成运动回放及分配缓冲区哨兵检查 |
| VQF 时序与故障 | 1 | 真实 VQF；抖动周期、零偏重置、非法输入、内部异常与故障锁存 |
| VQF 动态输入 | 4 | 60s 高速多轴轨迹及 0.5/1.5ms 抖动、200ms 全零加速度下的陀螺积分与恢复、持续高速 yaw 中的 20ms 加速度脉冲与恢复；VQF 两种标定流程也覆盖全零加速度及恢复 |

按场景运行，例如：

```powershell
ctest --test-dir build/host-tests --output-on-failure -R '^(ekf_|vqf_)'
```

## 官方 VQF 对照（可选）

额外需要官方 VQF 仓库副本，版本固定为 `86ba56bdd3158b9b05f9f9fe5596866ba326438c`。仓库地址：<https://github.com/dlaidig/vqf>。由用户准备参考源码，测试配置不会联网下载、修改或切换参考仓库。先用 `git -C C:/path/to/vqf rev-parse HEAD` 核对提交。

```powershell
cmake -S tests -B build/host-reference -G Ninja -DCMAKE_C_COMPILER=gcc -DCMAKE_CXX_COMPILER=g++ -DMC02_VQF_REFERENCE_TESTS=ON -DVQF_REFERENCE_DIR=C:/path/to/vqf
cmake --build build/host-reference --target vqf_reference_tests
ctest --test-dir build/host-reference --output-on-failure -R '^vqf_official_comparison$'
```

`VQF_REFERENCE_DIR` 指向仓库根目录，须包含 `vqf/cpp/vqf.cpp` 和 `vqf.hpp`；路径无效时配置直接失败，不静默跳过。该目标逐帧比较六组各 120000 帧输入的四元数与零偏（含全零加速度和高速输入），并检查时序和异常分支，参考实现启用 `VQF_SINGLE_PRECISION`。启用后注册 56 个用例；上面的命令只构建和运行额外的对照项。若运行这套配置的全部用例，先不带 `--target` 完整构建。

动态轨迹由解析 ZYX 姿态及其机体角速度、重力投影生成；高速测试的 yaw 角速度峰值为 15.6rad/s，姿态误差限 0.005rad，抖动测试对齐最后完成的内部周期，不包含不足一个周期的输出等待。脉冲测试先建立重力参考，再施加横向 30m/s² 脉冲，倾角误差限 0.05rad，最终恢复限 0.02rad。这些阈值只约束给定合成输入，不代表对抗环境的实测指标或通用精度保证。

历史 `tools/imu_tests/` 和 `tmp/` 专项保留原始记录，其中旧自动标定断言不再适用；当前应使用这里的入口。合成数值、主机耗时和模拟写入中断都不代表实板精度、CPU 实时性或真实断电恢复验收。

`gimbal_chassis_link_1/2` 验证 CAN 遥控有效样本序号、时间回绕、冻结旧帧超时、云台坐标变换和失联归零，并使用 `bench/` 回归旧版 Yaw 试车和录波。`can_receive_validation` 验证 `0x310` 只从 CAN1 的经典标准 8 字节数据帧进入。`control_and_remote_status_0/1` 分别验证两种协议的解码和正式固件的底盘控制逻辑。`referee_uart_dma` 覆盖 USART1 裁判数据的循环 DMA 和错误恢复。
