# J-Link + Ozone：IMU 数据采集

适用：DM-MC02 / STM32H723VGT6，Ozone 3.50b。工程文件：[tools/ozone/imu.jdebug](../tools/ozone/imu.jdebug)。模式选择、手动标定、保存零偏和赛前检查先看 [使用指南](user_guide.md)。本页负责接线、固件路径和曲线采集；当前启动后不会自动静止标定。

## 1. 固定使用哪份固件

默认读取现有 CLion Debug 输出：

```text
CubeMX/cmake-build-debug/dm_mc02.elf
```

路径相对于模板根目录；工程内部使用 `$(ProjectDir)` 相对定位，因此工程目录中的空格不需要另外转义。每次修改后重新构建，不能只因该路径存在文件就认为已包含最新代码。

以后改完代码先在 CLion 构建 Debug，再打开 `imu.jdebug`；Ozone 不负责编译 C 文件。如果使用 CMake Debug preset 或 Keil，修改 `imu.jdebug` 的这一行即可：

```c
File.Open("$(ProjectDir)/../../CubeMX/cmake-build-debug/dm_mc02.elf");
```

| 编译入口 | 可替换路径 |
| --- | --- |
| CLion 当前 Debug，默认 | `$(ProjectDir)/../../CubeMX/cmake-build-debug/dm_mc02.elf` |
| `cmake --build --preset Debug` | `$(ProjectDir)/../../CubeMX/build/Debug/dm_mc02.elf` |
| Keil AC6 | `$(ProjectDir)/../../build/keil/h723_framework.axf` |

只选一份，停止调试会话后再切换。不要按“文件存在”自动回退到另一份旧固件；没有 ELF 时先构建。程序更新后重新加载文件，并在需要更新控制板时执行下载；符号文件必须与板内固件一致。

## 2. 工程已经设置的内容

| 设置 | 值 |
| --- | --- |
| 芯片 | STM32H723VG |
| 接口 | SWD，1 MHz |
| J-Link 连接 | USB；未绑定某一序列号，多台连接时由用户选择 |
| RTOS | Ozone 自带的 Cortex-M FreeRTOS 插件 |
| 默认启动模式 | Download & Reset，须用户主动开始调试 |
| SP / PC | 从 `0x08000000` 的向量表读取，经过 Reset_Handler 初始化 |
| 数据采样 | 100 Hz，程序运行时后台读取 |
| 数据历史上限 | 64 MiB，通过 Ozone 的应用级偏好设置生效 |
| 输出文件 | `tmp/imu_YYMMDD_HHMMSS.csv` |

打开工程本身不会连接或烧录。SP/PC 回调只在之后主动下载或复位时执行；当前设置适用于没有 Bootloader 偏移的工程。增加 Bootloader 后需要重新确认向量表地址。

`Watched Data` 显示请求标志、保存标志、标定状态、合格窗口数、累计样本数，以及设备初始化状态、零偏是否可用、三轴窗口标准差、INS 有效状态、EKF 故障及矩阵状态。`Data Sampling` 预置下节的 23 个采样量，包含标定状态和保存标志。

14 个观察项分别设置为 2 Hz 刷新。表达式由脚本在每次打开时建立，不从 `.user` 重复恢复；临时添加的表达式需要写入脚本才能长期保留。窗口布局仍可正常保存，本机 `.user` 文件已排除出 Git。

## 3. 下次接板后的操作

1. 使用板子规定的供电方式；J-Link 接 VTref、GND、SWDIO、SWCLK，建议同时接 NRST。VTref 接板上 3.3V 作电压参考。确认转接线的具体针序，不按外观猜测。
2. 测试 IMU 时先断开电机动力或电机 CAN。当前模板会周期使能和发送电机命令。
3. 按 [使用指南](user_guide.md) 确认本次模式并构建固件，打开 `tools/ozone/imu.jdebug`，核对其产物路径。
4. 在 Ozone 选择 **Debug → Start Debugging → Download & Reset Program**。如停在 main，点击继续运行。
5. 调试模式启动为 `state=1 (IDLE)`；有保存值时会直接加载并解算，没有保存值时姿态未就绪。停机放稳后按 [使用指南](user_guide.md#第一次标定) 执行一次 `Script.Exec("ImuCalibrate");`；等待 `state=4 (SUCCEEDED)`、`ins_calibration_info.saved=true`、六窗口 / 30000 点和 `ins_info.valid=true`。比赛模式有保存值时为 `state=0`，无有效记录时为 `state=6`、姿态未就绪，两者均拒绝标定请求。
6. 从启动起可记录升温过程，但标定完成前的姿态无效；成功后另标记静止分析起点，保持同一姿态连续记录 3～5 分钟或按车辆需求延长。数据采样在程序运行时后台进行，不需循环打断点。
7. 按下一节停止采样并导出，复制采集说明模板填写，提供 CSV 与说明文件。

详细操作见 [使用指南](user_guide.md)，保存逻辑见 [Flash 保存说明](imu_flash_storage.md)。温度在初始化阶段可能尚未更新，无保存值且尚未完成标定时也没有可用姿态；分析时结合有效状态判断。成功保存后复位不会丢失零偏，整片擦除则会清除参数。导出或清空曲线无需复位目标。

不要在采集期间长时间暂停 CPU：暂停会改变采样时序，PWM 硬件也可能继续输出。停止“数据采样”与暂停“目标程序”是不同操作。

## 4. 停止采样与导出 CSV

打开 Ozone 的 **Console** 窗口，执行：

```c
Script.Exec("ImuExportCsv");
```

该函数将采样频率设为 0，等待窗口完成更新，再导出所有数据曲线。它不调用目标暂停、复位或下载。结果写入本工程的 `tmp/` 下，并在 Console 中报告成功或失败。

也可单独控制采样：

```c
Script.Exec("ImuStopCapture");  // 停止采样，CPU继续运行
Script.Exec("ImuStartCapture"); // 恢复100 Hz，保留已有历史
```

日期与时间使用导出时的电脑时间；同一秒重复导出可能使用相同文件名，应避免连续重复执行。导出后采样保持关闭，需要下一段记录时再手动恢复。

如果希望自行选择文件名，可在 **Data Sampling 的图形视图**中右键导出曲线。不要把 Setup 视图中的变量统计表当成完整时序数据；需要 CSV 中含有时间列及各变量的采样值。

导出并保存后，如果要清空上一段历史，在 Data Sampling 中使用 Reset Data，再开始新的一段。清空数据前先确认文件已经保存；不需要为清空曲线而重新下载固件。

## 5. 数据含义

| 分组 | 采样表达式 | 单位/说明 |
| --- | --- | --- |
| 角度 | `ins_info.control.angle_deg.pitch`、`roll`、`yaw_total` | 度；yaw 为连续角度 |
| 温度 | `bmi088_info.temperature` | °C |
| 陀螺 | `bmi088_info.gyro[0]`～`[2]` | rad/s，零偏可用后已扣应用零偏；调试模式首次标定前是未扣偏置读数 |
| 加速度 | `bmi088_info.accel[0]`～`[2]` | m/s²，传感器坐标系 |
| 应用零偏 | `bmi088_info.offsets_gyro_x/y/z` | rad/s；标定并保存成功后应用，两种模式启动均从 Flash 加载 |
| EKF 剩余偏置 | `quaternion_info.deviate[0]`、`[1]` | rad/s，滤波器估计 |
| 加热输出 | `imu_temp_pid.output` | PWM compare 计数，不是直接的百分比 |
| 有效与故障 | `ins_info.valid`、`quaternion_info.fault` | true/false |
| 初始化 | `bmi088_info.init_status`、`offsets_init`、`ins_calibration_info.total_samples` | 状态码、标志和样本数 |
| 标定与保存 | `ins_calibration_info.state`、`ins_calibration_info.saved` | 流程状态、当前零偏是否已保存 |

时间列由 Ozone 生成。100 Hz 是调试器后台读出频率，固件的 IMU 更新仍为 1 kHz；不是保存每一帧 IMU 原始采样。多个变量也不是固件内原子打包的同一快照，适合当前静止漂移分析，不用于证明 1 kHz 的控制相位或硬件采样同步精度。

图形量纲差别较大时，只显示 pitch/roll、温度或角速度中的一组来观察，导出仍保留全部采样量。记录超过缓存上限会覆盖最早数据，长时间采集前检查 Data Limit 和实际保留时长。

## 6. 交给分析的数据

保留原始 CSV，复制 [capture_notes_template.md](../tools/ozone/capture_notes_template.md) 到输出目录填写，文件名与 CSV 对应。至少注明固件路径/版本、板子放置姿态、供电和加热供电、电机状态、移动或暂停的时间。

首轮建议全程静止；需要测试转动时另开一段并记录动作时间。没有稳定平台或供电信息时，不根据曲线直接认定全部变化都来自算法。

## 7. 依据与验证边界

配置接口依据本机 Ozone 3.50b 的 UM08025 手册和 SEGGER 官方说明：

- [Ozone 手册](https://www.segger.com/downloads/jlink/UM08025)：项目脚本、后台采样、CSV 导出及日期时间宏。
- [Keil/ELF 入口注意事项](https://kb.segger.com/Ozone_detects_wrong_application_entry_point)：通过复位向量取得 PC。
- [J-Link 后台采样](https://kb.segger.com/J-Link_High-Speed_Sampling)：目标运行时读取变量。

初版曾在本机 Ozone 3.50b 离线加载工程，检查当时的 9 个观察项和 21 个采样项，并验证刷新、采样开关及重新打开无重复项。显式标定和持久保存版本现有 14 个观察项、23 个采样项；最新界面布局仍应在 Ozone 中核对。

2026-10-29 已通过 J-Link Commander 验证实际热态标定、Flash 保存、复位恢复、比赛模式读取/拒绝请求和切回调试模式保留参数，见 [保存验证记录](imu_flash_storage.md)。这不等于本页全部 Ozone 界面操作均已实板重测，也不等于长期漂移、动态响应和整车比赛验收。

`ImuCalibrate` 使用 [Ozone 3.50 官方手册](https://www.segger.com/downloads/jlink/UM08025_Ozone.pdf) 的 `Elf.GetExprValue` 和 `Target.WriteU8`：由当前 ELF 查地址，再写请求标志；比赛模式或忙时直接提示而不写入。实板请求验证使用 Commander，Ozone 脚本入口尚未单独实板重测。不要复用实验脚本中的固定 RAM 地址。
