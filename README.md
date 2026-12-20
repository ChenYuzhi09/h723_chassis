# h723_chassis

达妙 DM-MC02（STM32H723VGT6）+ FreeRTOS + HAL 的 H723 工程模板。新车从这里复制一份开始写。

**操作入口：[IMU 操作指南](doc/user_guide.md)**：按顺序完成标定、记录零偏和切换比赛配置，每次赛前检查单独列出。

> 当前状态：IMU 已支持标定后自动保存、启动读取；已上板验证保存、复位恢复和比赛模式拒绝标定。整车、动态响应和长期漂移仍需验收，详见各专项记录。

## 目录

```
h723_chassis/
├─ CubeMX/         CubeMX 工程：.ioc 和它生成的全部代码（Core、Drivers、Middlewares、USB_DEVICE、cmake）
├─ User/
│  ├─ App/         app.c/.h 负责启动与任务创建，config.h 保存应用配置
│  │  ├─ Task/     控制、CAN、INS、检测任务的入口与周期调度
│  │  └─ Module/   chassis.c/.h、yaw_control.c/.h 等功能模块，直接平铺
│  ├─ Device/      设备驱动：电机、遥控器、IMU、裁判系统、上位机
│  ├─ Algorithm/   纯计算：PID、滤波、卡尔曼、四元数、矩阵
│  └─ Bsp/         板级封装：CAN、串口、SPI、PWM、ADC、延时
├─ MDK-ARM/        Keil 工程（文件列表由 tools/keil_sync.py 从 CMake 同步）
├─ tools/          Keil 同步、调试采集、IMU 检查和系统辨识
└─ doc/            说明与验收记录（见文末[文档索引](#文档索引)）
```

CMake 入口是 `CubeMX/CMakeLists.txt`（CubeMX 只生成一次，之后归我们改），显式收集 `App`、`App/Task`、`App/Module`、`Device`、`Algorithm`、`Bsp` 中的 `.c`。新增文件后重新配置 CMake，并同步 Keil。源码在 `User/`，其余目录不要放自己的文件。

工具入口见 [H723 工具索引](tools/README.md)。

## 手动 Yaw 轨迹

F407 持杆时按 210°/s 满杆速度、3500°/s² 加速度上限生成目标角和速度。松杆时锁定最后的目标角，轨迹速度归零，由 H723 速度反馈制动。CAN1 `0x313` 发送同一拍的手动目标角和速度，`0x311` 继续提供惯导反馈和控制状态。两块板须使用配套固件。H723 手动角度环追差速度限为 ±3.0 rad/s，叠加上板轨迹速度后进入速度环，总力矩限幅仍为 ±2 N·m。

复测时同时记录 `chassis_remote_ctrl.dt7_rc.ch[0]`、`yaw_control.target.angle_deg`、`yaw_control.measure.angle_deg`、`yaw_control.target.reference_rate_rad_s`、`yaw_control.target.correction_rate_rad_s`、`yaw_control.measure.rate_rad_s` 和 `yaw_control.output.torque_nm`。

## 超级电容通信

超电使用下板 CAN2，与 Yaw 电机共用 1 Mbps 经典 CAN，采用 8 字节标准帧。帧布局以 `yyy_-captest_ENTERPRIZE25-fix/software/Core/Src/Communication.cpp` 中的实际收发为准，编解码见 [supercap.c](User/Device/supercap.c)。

- `0x210` 每 10 ms 下发裁判功率上限和缓冲能量。首发需要收到机器人状态和功率热量两种裁判帧。DCDC 请求默认开启；裁判允许底盘供电且两种裁判帧均在 500 ms 内更新时实际下发使能。可在 Watch 将 `supercap.dcdc_requested` 置为 `false` 手动关闭，Shift 不控制 DCDC。缓冲能量来源固定为 CAN。
- `0x211` 返回底盘功率、电容余量、缓冲能量和 DCDC 实际状态。反馈满 100 ms 无有效更新时，`supercap.rx.online` 变为 `false`，数值保留为最后一帧。

Watch 添加 `supercap` 即可同时查看请求、`referee_online`、发送记录 `tx` 和接收状态 `rx`。发送记录显示最近一次成功进入 CAN 发送队列的内容和时间，入队失败时保留上一条记录。对照 `dcdc_requested`、`tx.dcdc_enable`、`rx.feedback.dcdc_enabled` 可区分请求、命令和实际状态。

2026-12-10 超电收发已从 CAN3 迁至 CAN2，实物 CAN 线须同步迁移；尚未烧录实测。上车先抓取两种报文核对通信，确认反馈字段后再试 DCDC 请求。超电数据当前用于通信与诊断。

反馈全为零时，先看 `supercap.rx.frame_count` 是否增加。它只统计 CAN2 收到的经典 CAN 标准数据帧 `0x211`（8 字节）。若计数增加，看 `rx.raw` 的原始字节及 `rx.rejected_count`，后者仅统计负载校验失败。全零是合法负载，收到后 `rx.online` 会为真。参考超电固件初始化完成后会主动发送反馈，未下发 `0x210` 也能接收。若抓到的是 `0x052` 或其他帧，核对超电实际烧录版本。

## 编译

编译及同步步骤见[仓库编译说明](../README.md#编译)。

Keil 打开 `MDK-ARM/h723_framework.uvprojx`，使用 AC6 编译和 CMSIS-DAP 调试。Keil 左侧的 **App**、**Task**、**Module** 分别显示启动配置、任务和功能模块，`User/` 的头文件可从对应分组直接打开。

链接脚本：Keil 用 `User/Bsp/dm_mc02.sct`，GCC 用 `User/Bsp/dm_mc02.ld`，两者内存布局一致，改一个要同步改另一个。应用 Flash 使用前 768 KiB，末尾两个 128 KiB 扇区保留 IMU 参数；整片擦除会清空零偏。

### 编译产物位置

以下路径均相对于 `h723_chassis/`：

| 编译方式 | 固件文件 | 其他产物 |
| --- | --- | --- |
| Keil（AC6） | `build/keil/h723_framework.axf` | 同目录的 `h723_framework.hex`、`h723_framework.map` |
| CLion 普通 Debug 配置（默认构建目录） | `CubeMX/cmake-build-debug/dm_mc02.elf` | 同目录的 `dm_mc02.map` |
| CMake `Debug` 预设 | `CubeMX/build/Debug/dm_mc02.elf` | 同目录的 `dm_mc02.map` |
| CMake `Release` 预设 | `CubeMX/build/Release/dm_mc02.elf` | 同目录的 `dm_mc02.map` |

Keil 的 `.axf` 也是 ELF 格式，包含程序及调试信息；`.hex` 用于烧录，`.map` 用于查看链接布局和内存占用。GCC 当前默认生成 `.elf` 和 `.map`，不自动生成 `.hex` 或 `.bin`。

CLion 普通配置与同名 CMake 预设可能使用不同的构建目录，以 **设置 → 构建、执行、部署 → CMake → 当前配置的 Build directory（构建目录）** 为准。命令行若用 `cmake -B <目录>` 指定目录，产物就在该目录中。

同一配置再次成功编译会更新同名产物，不自动保存每次编译的历史版本。烧录或调试时应选择本次构建目录中的文件；编译失败时可能仍留有上次成功的旧文件。这些文件可由源码重新生成，通常不提交 Git；需要保留某次验收固件时，另行归档并记录对应源码提交和构建配置。

### CubeMX

- 外设、引脚、时钟、FreeRTOS 配置都改 `CubeMX/dm_mc02.ioc`，再 GENERATE CODE。每项含义见 `doc/cubemx_new_project.md`。
- `CubeMX/` 里只改 `/* USER CODE BEGIN */` 和 `/* USER CODE END */` 之间的内容，其余部分重新生成会被覆盖。
- 自己的文件一律放 `User/`。CubeMX 开了"删除不再生成的文件"，放进 `CubeMX/` 的文件可能被删。
- 工具链选 CMake：这样 FreeRTOS 用 GCC 移植层，GCC 和 Keil（AC6）都能编。不要切成 MDK-ARM。

## 代码格式化

模板根目录的 `.clang-format` 已配置好排版规则，使用编辑器即可应用，无需运行命令行。用编辑器打开整个 `h723_chassis` 文件夹，保留这份配置文件。

### CLion（推荐，自带 ClangFormat）

模板的 CMake 入口在 `CubeMX/CMakeLists.txt`，直接打开模板根目录可能只作为普通文件夹打开。若源码提示“此文件不属于任何项目中的目标”，先在项目树右键 `CubeMX/CMakeLists.txt`，选择 **Load CMake Project（加载 CMake 项目）**。使用 `CubeMX/CMakePresets.json` 中的 `Debug` 配置，并确保 STM32CubeCLT 的 CMake、Ninja 和 GNU 工具链在 PATH 中；等待 CMake 配置成功后，`User/` 源码会归入 `dm_mc02` 目标。

若加载后项目树只显示 `CubeMX/`，通过 **Tools → CMake → Change Project Root** 将显示根目录设为 `h723_chassis/`。已有项目需要刷新时，执行 **Tools → CMake → Reload CMake Project**。若配置失败，先查看 CMake 窗口中的第一条错误，不要逐个手工把源码添加到目标。此提示关系到项目索引，代码格式化仍可单独使用。加载方法见 [CLion 官方说明](https://www.jetbrains.com/help/clion/reloading-project.html)。

如果使用 CLion 自己创建的普通 `Debug` 配置，它不一定采用同名的 CMake 预设。工程会在 `project()` 前默认加载 ARM GCC 工具链文件，无需额外填写选项。若要显式指定，可在 **设置 → 构建、执行、部署 → CMake → CMake options（CMake 选项）** 中添加：

```text
-DCMAKE_TOOLCHAIN_FILE=cmake/gcc-arm-none-eabi.cmake
```

这里的路径相对于 CMake 源码目录 `CubeMX/`。工具链文件会设置 ARM 裸机目标和编译检查方式。更新工程后先执行 **Tools → CMake → Reload CMake Project**；若旧缓存仍导致 `unrecognized option '--major-image-version'`，检查是否显式指定了错误的工具链，并执行 **Reset Cache and Reload Project（重置缓存并重新加载项目）**。配置入口见 [CLion CMake 配置说明](https://www.jetbrains.com/help/clion/cmake-profile.html)。

1. 打开 **设置 → 编辑器 → 代码样式 → C/C++ → 常规**（Settings → Editor → Code Style → C/C++ → General）。
2. 将格式化引擎选为 **Clang-Format**；旧版本可能显示为 **Enable ClangFormat**。
3. 打开自己的 `.c/.h` 文件，按 **Ctrl + Alt + L**，或选择 **Code → Reformat Code**，即可按项目规则排版。选中部分代码后执行，只格式化选中部分。

批量整理时，在左侧项目树选中 `User/` 文件夹，右键选择 **Reformat Code（重新格式化代码）**。不需要额外安装格式化插件。设置入口见 [CLion 官方说明](https://www.jetbrains.com/help/clion/clangformat-as-alternative-formatter.html)。

### VS Code（Microsoft C/C++ 扩展）

1. 在扩展面板安装微软发布的 **C/C++**（`ms-vscode.cpptools`）。
2. 打开设置，搜索 `C_Cpp.formatting` 并设为 `clangFormat`；搜索 `C_Cpp.clang_format_style` 并设为 `file`，使用项目的 `.clang-format`。
3. 打开自己的 `.c/.h` 文件，右键选择 **使用…格式化文档（Format Document With…）→ C/C++**，也可以将它设为默认格式化程序。
4. 以后按 **Shift + Alt + F** 即可格式化当前文件。

扩展说明见 [VS Code 官方文档](https://code.visualstudio.com/docs/cpp/cpp-ide)。

日常只整理自己维护的文件；批量操作选择 `User/`，测试代码可单独选择 `tests/`。不要选整个工程，以免重排 `CubeMX/` 生成代码和第三方库。启用“保存时格式化”也会影响打开的生成文件，建议先使用快捷键手动格式化。

## 运行时

### 启动流程

`main()` 初始化外设 → 启动调度器 → 唯一的 CubeMX 任务 `startup_task`（最高优先级）：
初始化 USB → 调 `User/App` 的 `app_start()` 初始化设备、用 `xTaskCreate` 创建其余任务 → 删除自己。

### IMU

姿态解算在 `User/App/config.h` 通过 `INS_ALGORITHM_DEFAULT` 选择，当前默认 `INS_ALGORITHM_VQF`；改为 `INS_ALGORITHM_EKF` 可恢复原 EKF 分支。标定、温控与 Flash 零偏流程共用，VQF 接入和验证范围见 [VQF 六轴说明](doc/vqf_integration.md)。本轮尚未上板验证 VQF。

从第一次上电到切换比赛配置，请按 [使用指南](doc/user_guide.md) 操作。模式只控制 IMU 标定权限和零偏来源，尚无整车调试/比赛状态机；CMake/CLion 的 Debug、Release 不决定标定权限。

`User/App/config.h` 中 `IMU_CALIBRATION_MODE_DEFAULT` 默认是 `IMU_CALIBRATION_FLASH_CALIBRATE`。调试模式人工停机放稳后，在 Ozone 执行一次 `Script.Exec("ImuCalibrate");`，等待热态标定与自动保存成功。Flash 模式启动均读取本板记录。切到 `IMU_CALIBRATION_FLASH_ONLY` 后拒绝标定请求，没有有效记录时显示 `INS_CALIBRATION_REQUIRED`、姿态未就绪。无需手抄三轴零偏或修改三个常量。模板未增加整车电机使能门，调试请求前须人工停机放稳。

重点查看 `ins_calibration_info.state`、`ins_calibration_info.saved` 和 `ins_info.valid`。`state=4` 表示本次标定已保存并应用，`saved=true` 表示当前零偏已持久保存；参数是否满足本车漂移要求仍需测量。Flash 区域、保存失败处理和测试记录见 [持久保存说明](doc/imu_flash_storage.md)。

BMI088 陀螺当前默认输出率为 1000 Hz、低通带宽为 116 Hz；INS 任务保持名义 1 kHz。选择依据及尚未完成的动态验证见 [带宽选择](doc/imu_bandwidth_choice.md)。

已修复四元数归一化、斜放启动对齐和观测恢复增益问题；协方差使用 Joseph 更新，矩阵失败显式报错并锁存解算故障。早期修复的 34 项离线回归及限制见 [IMU 漂移修复说明](doc/imu_drift_fix.md)；当前显式标定流程的测试入口与上板结果见 [标定流程](doc/imu_calibration_flow.md)，不能用历史通过数代替当前全量验证。

整车下一阶段按 [上板验收清单](doc/hardware_acceptance.md) 分项记录，先做断开电机动力的遥控映射与目标核对，再做架空轮向和反馈验证。

J-Link + Ozone 采集入口：[tools/ozone/imu.jdebug](tools/ozone/imu.jdebug)，默认使用 CLion Debug ELF，预设 100 Hz 采样。接线、下载和 CSV 导出见 [Ozone IMU 采集指南](doc/ozone_imu_capture.md)。

### 底盘控制

`User/App/Module/chassis.c/.h` 实现四轮全向底盘，`control_task.c` 负责 1 ms 调度、遥控快照和 VOFA；底盘状态通过 `chassis` 观察，在 Keil 的 Module 分组可直接打开。遥控数据从上板经 CAN1 转发。左拨杆中位为跟随档，上位在右拨杆上端时为小陀螺档、右中时为跟随展开档。左摇杆按云台朝向平移，右摇杆控制云台。四个 M3508/C620 各自运行速度 PID，CAN3 ID 1～4 依次为左后、左前、右前、右后，中心到轮心 0.30 m。几何假设、参数和验证入口见 [底盘说明](doc/chassis.md)。

跟随档按 Yaw 电机编码器的相对角对齐云台，底盘 IMU 提供转动阻尼。小陀螺档按设定速度旋转。遥控、底盘 IMU 或 Yaw 编码器反馈超时后，底盘四路电流指令清零并清除速度 PID 状态。

`detect_info`（`User/App/Task/detect_task.h`）每 1 ms 更新以下调试标志，不参与控制：

- `remote_online`：遥控是否在线；
- `chassis_motor_online[4]`、`dm_motor_online[4]`：各电机是否在线；
- `imu_valid`：姿态解算是否有效。

观察上板遥控报文用 `can1_remote_raw`，观察最后解码样本及接收时间用 `chassis_remote_ctrl`。在线状态看 `detect_info.remote_online`。

还没上板验证的地方见 `doc/KNOWN_ISSUES.md`。

### 遥控数据

下板从 CAN1 接收上板转发的遥控数据。若在主机测试或复用模板时需要切换 DT7 / AT9S 解析，使用 `config.h` 的协议选项：

```c
#define REMOTE_CONTROL_PROTOCOL REMOTE_PROTOCOL_DT7_DBUS
```

新增遥控协议时，分配新的 `REMOTE_PROTOCOL_...` 编号，补齐 `config.h` 的支持检查、`remote_control.h` 中的帧长和数据定义、`remote_control.c` 中的解析及通道映射。选择尚未实现或拼写错误的协议会报编译错误。旧宏 `REMOTE_CONTROL_AT9S_SBUS_ENABLE` 的兼容逻辑已删除，构建统一使用 `REMOTE_CONTROL_PROTOCOL`。

### 通信接口

- CAN1 接收上板转发的遥控与 Yaw 数据。USART1 由 BSP 启动 HAL 循环 DMA 接收裁判数据，UART7 发送 VOFA 数据。
- 裁判解析按字节流拼帧，保留半帧，跳过噪声和坏 CRC；最大单帧 256 字节，已实现命令还会检查负载长度。
- 上位机发送：`mini_pc_transmit_info(data, length)`，返回 USB 状态 0=成功、1=忙、2=失败；单次最多 2048 字节，成功提交前会复制数据。接收由单个任务调用 `mini_pc_read(buffer, capacity)`，返回实际字节数。512 字节接收队列满时丢弃新数据，可通过 `mini_pc_rx_dropped_bytes()` 统计；这里不预设业务报文格式。
- IMU 初始化或采样失败时锁存故障，`ins_info.valid=false`，停止解算并关闭加热，需重新初始化或复位。SPI 每字节超时上限为 2 ms，第一次失败后跳过本次操作的剩余传输；温度达到 60℃ 时停热。标定权限由 `IMU_CALIBRATION_MODE_DEFAULT` 选择，可通过构建参数覆盖。
- PID 遇到 NaN/Inf 输入或计算结果时清零，正常输入恢复后可重新计算；位置式死区内清零输出和历史，`pid_clear()` 同时清微分滤波状态。增量式死区仍保持输出。
- CAN 电机反馈只接受标准数据帧、8 字节负载，读取失败不更新在线时间，中断中排空 FIFO。
- 新编译固件可观察 `fdcan_diagnostics[0..2]`（CAN1/2/3）：`tx_queued/tx_failed` 为 HAL 入队成功/失败次数，`rx_frames/rx_rejected/rx_read_failed` 为出 FIFO 帧数/格式拒绝数/读取失败数，`rx_fifo_loss_events/bus_off_events` 为 FIFO 丢失事件及 bus-off 次数。计数从上电累计、自然回绕，跨字段读取不保证同一帧；FIFO 丢失事件不等于精确丢帧数，入队成功不等于发送完成或获得 ACK。发送周期和控制行为不受计数影响，统计验证范围见 [已知问题](doc/KNOWN_ISSUES.md)。
- 栈溢出调用 `app_fault_stop()`，关加热、清软件输出后触发 MCU 复位。
- RLS 为单输出模型 `Y = X^T W`：`rls_init(&rls, n, n, 1)`，填入 `data.X` 和 `data.Y[0]` 后调用 `rls_update()`，检查 `mat_status`。遗忘因子用 `rls.lamda` 设置为 (0,1]。

### 轨迹限制器（按需使用）

`User/Algorithm/trajectory_limiter.c/.h` 是独立的纯计算模块，无动态内存，不自动接入控制任务。移植自参考 H7 模板，保留 XDU-IRobot 的 MIT 版权声明。

```c
#include "trajectory_limiter.h"
#include <math.h>

static TrajectoryLimiter limiter;

/* 初始化一次：以下单位假设目标是 rad。 */
bool ready = trajectory_limiter_init(&limiter, 2.0f, 4.0f) /* rad/s、rad/s² */
             && trajectory_limiter_reset_at(&limiter, initial_position);

/* 控制循环中按需调用，dt_s 是实际更新间隔，单位秒。 */
if (ready && trajectory_limiter_set_target(&limiter, target_position))
{
    float planned_position = trajectory_limiter_update(&limiter, dt_s);
    if (isfinite(planned_position))
    {
        /* 将 planned_position 作为位置 PID 的目标。 */
    }
}
/* 失败时由应用处理 limiter.status，不将 NaN 传给控制器。 */
```

初始化和配置接口返回 `bool`，速度/加速度限制必须是有限正数；更新失败返回 `NaN`，保留数值状态并记录 `status`。内部用 `double` 累积，公开输入/输出仍为 `float`。`trajectory_limiter_is_at_target()` 同时要求位置误差小于容差和规划速度归零。

轨迹按加速度限制制动；运动中把目标移到制动距离以内时，会越过目标再返回。降低速度上限时，已有超速按加速度限制逐渐消退。用于速度目标平滑时，两个限制参数单位相应为“速度单位/s”和“速度单位/s²”。算法推导、开源对照、接口变化和验证范围见 [轨迹限制器说明](doc/trajectory_limiter.md)。

## 测试

主机测试使用桌面 GCC/G++、CMake、Ninja，不能使用 arm-none-eabi-gcc；Windows 需将桌面编译器的 bin 目录加入 PATH：

```bash
cmake -S tests -B build/host-tests -G Ninja -DCMAKE_C_COMPILER=gcc -DCMAKE_CXX_COMPILER=g++
cmake --build build/host-tests
ctest --test-dir build/host-tests --output-on-failure
```

主机测试覆盖遥控、底盘、CAN、姿态解算和校准。详见 [测试说明](tests/README.md)。

测试使用真实业务源码和 HAL/USB 桩，覆盖 CAN 直接输出、使能重试及接收校验，USB 状态和队列，两种遥控协议、离线保留数据、时间戳超时和回绕、诊断标志，DMA 接收和重启，裁判拆包重同步、64 位时间戳，PID 异常恢复，IMU 故障停热、两种标定分支、故障复位及 RLS 收敛。

## 代码约定

本模板以 [电控组编码与协作规范](doc/coding_standard.md) 为执行依据，该文档已按本项目调整。下面是日常开发要点，完整的命名、目录、排版、接口注释和嵌入式约束见该文档；模块职责与后续可复用性改进点见 [复用性检查](doc/reusability_review.md)。

- **编码 UTF-8 无 BOM；工作区换行 CRLF，Git 仓库保存 LF**。由 `.gitattributes` 自动处理提交与检出，无需上传前手动转换。
  Keil 要设一次：Edit → Configuration → Editor → Encoding 选 **Encode in UTF-8 without signature**，否则中文注释显示乱码。
- 命名照 RoboCore：文件名、函数、变量、结构体成员全小写 + 下划线（`bsp_can.c`、`pid_init()`、`limit_output`）；类型大驼峰（`PidInfo`、`Matrix`）；宏和枚举常量全大写。例外：卡尔曼的矩阵名（`A`、`H`、`K`…）沿用数学写法，裁判系统协议结构体的 `xxx_t` 沿用官方文档。
- 上述命名及现有目录布局是已确认的项目约定；遇到规范与现有代码或需求冲突时先询问，再修改，已实施但尚未确认的规范调整也需确认。协作执行规则见[仓库协作约定](../AGENTS.md#h723-专用约定)。
- 自主维护的 C 代码按 `.clang-format` 排版：4 空格缩进、花括号独占一行、指针写为 `Type *name`。仅格式化 `User/` 和 `tests/`，不批量格式化 CubeMX 生成代码及第三方库。
- **交给 DMA 收发的数组前面必须加 `DMA_BUFFER`**（`bsp_mcu.h`），并在行尾注释是哪个外设的 DMA。DMA 访问不到默认放变量的 DTCM，不加的话编译照样通过，运行时却收不到数据。该段上电不清零，不能依赖初始值。
- GCC 用的链接脚本是 `User/Bsp/dm_mc02.ld`（CubeMX 那份加了 DMA 段）。CubeMX 重新生成后若 `CubeMX/STM32H723xG_flash.ld` 有变化，手动合并过来。
- 中断里要调 FreeRTOS 的 `xxxFromISR`，中断优先级数值必须 ≥ 5。
- `malloc` 只在初始化时用，不 `free`，不在循环里申请（原因见 `doc/cubemx_new_project.md` 第 7 节）。
- 微秒延时 `delay_us` 用 DWT 周期计数器，阻塞、不让出 CPU，只用于初始化等短等待；任务里等待用 `vTaskDelay`。

## 文档索引

| 当前任务 | 从这里开始 |
| --- | --- |
| 上下板联调 | [DR16 转发与底盘输入](doc/gimbal_chassis_link.md) |
| 底盘运动 | [底盘坐标、参数与验证](doc/chassis.md) |
| IMU 上板 | [标定操作](doc/user_guide.md) · [硬件验收](doc/hardware_acceptance.md) |
| 查历史评审 | [模块组织](doc/module_organization_review.md) · [可读性](doc/readability_review.md) · [CPU 开销](doc/cpu_optimization_review.md) |

### 专项资料

| 文档 | 内容 |
| --- | --- |
| [doc/user_guide.md](doc/user_guide.md) | IMU 标定、模式切换与赛前检查的操作步骤 |
| [doc/hardware_acceptance.md](doc/hardware_acceptance.md) | 上板验收清单，按阶段分项记录 |
| [doc/KNOWN_ISSUES.md](doc/KNOWN_ISSUES.md) | 已知问题与尚未上板验证的部分 |
| [doc/coding_standard.md](doc/coding_standard.md) | 编码与协作规范 |
| [doc/cubemx_new_project.md](doc/cubemx_new_project.md) | CubeMX 配置说明 |
| [doc/chassis.md](doc/chassis.md) | 底盘几何假设、参数与验证入口 |
| [doc/trajectory_limiter.md](doc/trajectory_limiter.md) | 梯形轨迹、动态改目标、接口及开源依据 |
| [doc/vqf_integration.md](doc/vqf_integration.md) | VQF 六轴接入与验证范围 |
| [doc/imu_flash_storage.md](doc/imu_flash_storage.md) | 零偏 Flash 区域、保存失败处理与测试记录 |
| [doc/imu_calibration_flow.md](doc/imu_calibration_flow.md) | 显式标定流程的测试入口与上板结果 |
| [doc/imu_bandwidth_choice.md](doc/imu_bandwidth_choice.md) | 陀螺带宽选择依据与动态验证 |
| [doc/imu_drift_fix.md](doc/imu_drift_fix.md) | IMU 漂移修复的离线回归与限制 |
| [doc/ozone_imu_capture.md](doc/ozone_imu_capture.md) | Ozone 采集接线、下载与 CSV 导出 |
| [tests/README.md](tests/README.md) | 主机测试入口与可选官方 VQF 对照 |

## Reference

- https://vqf.readthedocs.io/en/latest/index.html
- https://github.com/DusKing1/vqf-c

## 迁移目录与共享工程

工程内部使用相对路径；本机 STM32CubeCLT、ARM GCC、CMake、Ninja 和 Python 的安装位置通过 PATH、IDE Toolchain 或 `PYTHON_EXE` 配置。CMake 缓存包含创建时的绝对路径，移动或重新克隆工程后应重新配置，不能把旧 `CMakeCache.txt` 当作共享配置。

CLion 打开本工程的 `CubeMX/CMakeLists.txt`；已有项目可重新打开工程并 Reload CMake。格式规则来自项目根目录 `.clang-format`，格式化程序使用 IDE 自带的 clang-format。`.clang-format` 是配置文件，不是可执行程序路径。个人工作区、构建目录、调试会话和 EmberProbe 操作记录保持在本地。
