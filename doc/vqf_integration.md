# VQF 六轴接入

已完成本板 DAP 短时观察与 GCC Debug DWT 耗时测量，最新结果及限制见 [DAP 上板验证](dap_vqf_validation.md)。

后续时序、性能复查和剩余工况问题见 [VQF 复查记录](vqf_review.md)，包括低速转动被识别为静止的限制与本轮修复。

Keil AC6 必须使用 `-ffp-mode=full`，已在工程 C/C++ 的 Misc Controls 中设置。AC6 默认 std 模式假设不存在 NaN/Inf，算法及其他模块仍依赖 `isfinite` 异常检查；初始化现已改为显式状态，移除 NaN 标记并不代表可以启用有限数假设。`vqf.c` 会拒绝 `__FINITE_MATH_ONLY__=1` 的构建。配置同步工具保留这项选项。

全工程复查：`quaternion.c`、`matrix.c` 使用 `memcpy` 后检查 IEEE-754 指数位，PID、INS、RLS、轨迹限制、BMI088 零偏设置和 Flash 记录校验直接使用 `isfinite()`。位模式写法也不等于允许有限数编译假设：用 AC6 6.22、Cortex-M7、`-O2 -ffp-mode=std` 编译等价最小函数时，普通 `isfinite(float)` 和 `memcpy` 位模式有限数判断均生成恒真返回；full 模式保留实际检查。复现源文件与汇编在 `tmp/float_mode_audit_20261030/`。因此当前保留全局 full，而不是只给 VQF 单文件设置；后续若要改成按文件选择浮点模式，需另行审查计算产生的异常、优化后汇编与异常注入行为。参考 [Arm 浮点模式说明](https://documentation-service.arm.com/static/671fa191ad463325b23263ce)。

2026-10-30 使用 AC6 6.22 对同目录工程副本完整 Rebuild：0 errors / 0 warnings（原默认模式有 20 条 NaN 警告）。默认模式现在被编译保护拒绝；full 模式通过 `-Wall -Wextra -Werror` 单文件检查。五项主机回归和默认 GCC 固件构建通过。完整 AC6 日志在 `tmp/vqf_keil_20261030/rebuild.log`。这项配置会改变浮点代码生成，之前 Keil 体积和耗时不能直接沿用；GCC 性能记录不受该 Keil 设置影响。

在 `User/App/config.h` 修改 `INS_ALGORITHM_DEFAULT`，可选 `INS_ALGORITHM_VQF`（默认）或 `INS_ALGORITHM_EKF`。编译时只接入所选算法。手动校准权限独立由 `IMU_CALIBRATION_MODE_DEFAULT` 选择。

新增 `User/Algorithm/vqf.c/.h`，实现独立实例的六轴 VQF；无 HAL、FreeRTOS 或动态内存。参考项目提供的 `轮腿/散/VQF_filter.c/.h`，以 Daniel Laidig 官方实现核对核心计算，保留 MIT 来源说明。算法内部保留参考字段名称，公开接口为 `vqf_init()`、`vqf_update()`、`vqf_reset_bias()`。

## 显式初始化状态

VQF 不再主动赋值 `NAN`，也不再调用 `isnan()` 判断滤波初始化。五组滤波器分别用 `VqfFilterStatus.ready` 和 `samples` 表示初始化状态及累计样本数；初始化完成前累计均值，达到原时间条件后转为正常 IIR 更新。`vqf_reset_bias()` 仅重置相关估计的状态，保持姿态及加速度倾斜滤波状态。算法公式和参数保持原样，官方数值对照与四种 INS 流程测试通过。

实例由 744 B 增为 784 B，无动态分配；旧性能复查中的资源数字对应此前版本。当前 GCC Debug Flash 为 148568 B、DTCM 为 75864 B；AC6 完整 Rebuild 为 0 errors / 0 warnings，日志在 `tmp/vqf_keil_20261030/explicit_state_rebuild.log`。仍保留 `isfinite()` 和完整浮点模式，以检测实际计算异常。

## 数据与状态

- 输入为 BMI088 已扣除 Flash 基础零偏的角速度（rad/s）及加速度（m/s²）；VQF 仅估计剩余零偏，不自动写入 Flash。
- VQF 直接使用传感器加速度及内部双精度滤波，不再串联 EKF 的外部二阶低通。`ins_info.imu.accel_m_s2` 因此在 VQF 模式为未经过该外部低通的数据。
- 四元数采用 `[w,x,y,z]`。INS 继续沿用原有角度数组顺序、项目轴映射、角速度输出和累计 yaw；不套用参考文件中另外一套 pitch/roll 命名。
- `vqf_info.q`、`bias`（rad/s）、`restDetected`、`fault` 可在调试器观察。`ins_info.valid` 仍是业务读取姿态的有效标志。没有有效 Flash 零偏时仍不启动姿态解算。
- 人工标定成功保存并应用新基础零偏后，清掉 VQF 旧残余零偏、对应滤波统计和未完成采样，保留姿态。保存失败仍保留原零偏及估计状态。
- 传感器或解算异常继续锁存故障、姿态无效并停热，不自动重启。VQF 检查非有限输入、超范围输入、求逆失败和异常四元数。

## 时间处理

初始化周期为 0.001 s。更新接口接收 DWT 实测 `dt`，按时间加权累积输入，每累计一个周期执行一次固定周期 VQF，因此不会把延迟的采样直接当成一个 1 ms 样本，也不逐帧重新初始化滤波器。输出最多滞后一个内部周期。

全零加速度不提供倾斜参考，此时跳过加速度校正与零偏观测更新，继续陀螺积分，不锁存解算故障；恢复非零输入后继续校正，与官方六轴实现保持一致。调用方仍须检查传感器通信及数据有效性，不能用这一行为识别数据卡死。非有限输入、超范围输入、非法时间和内部数值异常仍锁存故障。动态合成回归覆盖高速多轴、周期抖动、全零加速度和脉冲恢复，见 [测试说明](../tests/README.md)；不能替代板上动态验证。

这种处理把每次读数视为该段时间的代表值，不能重建调度延迟期间没有采集到的真实运动；BMI088 加速度/陀螺 ODR 不同、样本不同步和数据新鲜度问题仍需进一步采集验证。Flash 保存暂停由原 INS 流程丢弃旧帧并重置 DWT 时基。VQF 接口仅接受 `(0, 0.02] s` 的更新间隔，超出时进入故障，避免无限追赶和长时间盲积分。

## 验证记录（2026-10-30）

最初使用独立测试入口 `tmp/vqf_20261030/`。现已将四种算法/标定组合的流程覆盖迁入正式 `tests/test_imu_flow.c`，不依赖 `tmp/`；官方数值对照已迁为正式入口的可选目标，配置见 [测试说明](../tests/README.md)，历史独立入口保留。`fixture.inc` 和 `flow.c` 从现有测试生成并适配新分支，保留生成脚本；真实 INS、BMI088、SPI、PID、Flash 保存层参与流程测试。EKF 在这些流程测试中仍使用原有桩，真实 EKF 数值回归已从 `tools/imu_tests/` 迁入正式 `tests/`，与流程测试的解算桩分开。

五个测试目标通过：

- 六组各 120000 帧、1 kHz 的静止、斜放、恒速旋转、混合输入、全零加速度及高速输入，与官方 VQF 单精度姿态/双精度滤波配置逐帧对照。四元数最大距离约 `2.719e-7`，零偏最大差为 0。此距离是四元数分量范数，不是角度精度。
- 额外检查抖动采样间隔、残余零偏清理、姿态保留、非法时间和输入、故障锁存、重新初始化。
- EKF/VQF × 调试/比赛四种流程组合：未标定未就绪、Flash 恢复、请求权限、标定窗口、运动/方差/温度拒绝、超时、保存失败保留旧值、故障停热。

四种 ARM GCC Debug 固件组合构建通过，Keil 工程新增文件列表已同步。默认 VQF 固件位于 `tmp/chassis_20261030/firmware/dm_mc02.elf`；另外三个组合位于 `tmp/vqf_20261030/arm_*`。

官方对照版本：`https://github.com/dlaidig/vqf`，提交 `86ba56bdd3158b9b05f9f9fe5596866ba326438c`。测试 CMake 中的 `OFFICIAL` 指向工作区外层 `tmp/vqf_official`；复现前克隆到该位置并切换指定提交。固件本身不依赖此目录。

```text
cmake -S tmp/vqf_20261030 -B tmp/vqf_20261030/build -G Ninja -DCMAKE_C_COMPILER=C:/msys64/ucrt64/bin/gcc.exe -DCMAKE_CXX_COMPILER=C:/msys64/ucrt64/bin/g++.exe
cmake --build tmp/vqf_20261030/build
ctest --test-dir tmp/vqf_20261030/build --output-on-failure
```

旧 `tmp/imu_calibration_validation_20261029/` 保留为历史记录，不作为当前回归入口。正式 `tests/` 已恢复故障测试并迁入完整流程，默认 48/48 用例通过；这里的 EKF 流程仍使用解算桩，不能替代真实 EKF 数值回归。

本轮没有烧录或发起标定。VQF 的板上执行耗时、调度裕量、冷启动、多次上电、动态延迟和长期漂移尚未实测；六轴 yaw 仍可能漂移，在线偏置估计也不等于允许自动标定或自动保存。
