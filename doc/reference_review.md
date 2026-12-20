# reference templete 开源项目借鉴审阅

审阅日期：2026-10-26。对象：工作区 `reference templete/` 中的 13 个项目；对照项目：`mc02_h723_framework`。

本文是待决策的借鉴清单，不代表已经移植或批准修改。此次只新增本文，不调整固件、命名、代码规范和默认控制行为。

## 1. 阅读范围与结论依据

检查了各项目的目录、说明、许可证和关键自有源码，并对下文涉及的核心实现进行交叉阅读。没有逐行审计全部 HAL、RTOS、生成代码和第三方依赖，没有运行这些项目的整机程序，也没有用实机验证性能。本文的“已实现”表示本地存在相应实现，不等于已经在 MC02 上验证。

全部结论针对本地快照，未拉取上游更新。定位以文件名和函数名为主；本地未提交修改不包含在 Git 提交号中。

| 项目 | 本地 HEAD | 主要内容 | 本轮最值得关注的方向 |
| --- | --- | --- | --- |
| cod_-h7_-template | ff1a557 | 当前模板的同源 C 工程 | 板级适配、基础算法和最小控制链 |
| COD_RoboCore | 4ba8b1d | 分层 C 框架 | 校准、数据时效、电机抽象、仿真与设计记录 |
| OmniInfantry | d83ba86 | 双板步兵 C 工程 | 多输入来源、自瞄预测、底盘跟随、控制算法实验 |
| rmcod2026_-sentry | 5e94b3d | MC02 双板哨兵 C 工程 | 舵轮、板间分工、热量与功率控制场景 |
| basic_framework | 1a136eb | 模块化 C 框架 | 电机实例、控制器选项、消息中心 |
| StandardRobotpp | 2722e0d | 主要使用 C 的多车型框架 | 车型配置、设备覆盖、通信与测试信号 |
| UIML | 36fe61a | C/C++ 服务框架 | 配置、服务依赖、SoftBus、命令行调参 |
| taproot | 2e3b59b8 | 基于 modm 的 C++ 框架 | 命令调度、机构动作、数学类型、测试与观测 |
| XRobot | 15bff04e | Python 模块管理和代码生成工具 | 配置生成、依赖管理、模块脚手架 |
| rpl | 58c9c2c | C++20 协议库 | 编译期协议描述、流解析、静态存储、测试 |
| standard_robot_pp_ros2 | e5af8d2 | ROS2 串口桥接 | 固件与 ROS 话题之间的适配 |
| Serial_Port_Assistant | af97031 | Python 上位机 | 具名调试量、曲线、数据导出 |
| RM2024-PowerModule | 23613f8 | C++ 功率控制模块 | 功率模型、在线拟合、功率分配与能量外环 |

两个容易误判的地方：StandardRobot++ 的名字不代表它是完整 C++ 框架；当前 XRobot 快照也不是 LibXR 嵌入式运行库本身。`hardware/RM2024-PowerModule` 本轮看到的重点是控制软件，不能由目录名推断它提供完整电源硬件方案。

## 2. 最适合当前模板的优先顺序

这里的优先级是建议，不是实施安排。规模指引入本模板的相对改造量，不是原项目大小。

| 优先级 | 建议 | 直接收益 | 规模 |
| --- | --- | --- | --- |
| P1 | 具名 PID 参数，明确采样周期语义 | 消除七元素数组的阅读负担，防止改周期后误调参 | 小至中 |
| P1 | IMU 静止校准判据与安装方向配置 | 防止运动中采样得到错误零偏，减少换板安装错误 | 中 |
| P1 | 加热占空比、限幅、温度和周期具名化；记录实际曲线 | 能解释“加热慢/过冲/饱和”，为调整参数提供证据 | 小至中 |
| P1 | 数据与接收时间一致的快照、统一在线判据 | 避免旧数据与新时间拼在一起，减少跨任务误读 | 中 |
| P1 | 电机实例配置、组帧归属与冲突检查 | 加电机时少改驱动分支，降低 CAN ID/槽位冲突 | 中 |
| P1 | 具名调试量、限速输出、曲线保存 | 调 PID、IMU、功率控制时能量化比较 | 中 |
| P2 | CAN 接收队列、溢出计数、任务耗时观测 | 使中断负担、积压和调度抖动可观察 | 中 |
| P2 | 小型静态消息接口、任务配置表 | 多机构扩展时减少跨模块全局变量和重复初始化 | 中 |
| P2 | 协议描述集中、解析边界测试 | 降低固件/上位机/ROS2 定义不同步的概率 | 中 |
| P2 | 算法原文件参与主机测试与仿真 | 防止“仿真中的算法”和上板算法各写一份 | 中 |
| P3 | 完整命令调度、运行时 YAML、模块包管理 | 大型多机构工程收益更明显 | 大 |
| 按车型 | 功率控制、舵轮、自瞄、热量与解卡 | 当前单电机模板之外的车辆能力 | 中至大 |

当前模板已具备实际 IMU dt、无效数据停加热、过温保护、遥控合法帧时间戳、UART 循环接收、裁判系统流解析、USB 接收队列和主机测试等基础。借鉴应在这些基础上补齐缺口，不应为了“换框架”退回较弱实现。

## 3. COD_RoboCore：最接近本项目的工程化参考

### 01. 零偏校准使用均值和方差共同判定

[gyro_bias.c](<../../reference templete/COD_RoboCore/03_algorithm/attitude/gyro_bias.c>) 的 `gyro_bias_add()` 使用 Welford 方法在线计算三轴均值和方差，`gyro_bias_result()` 分别返回样本不足、非静止、零偏过大和成功。

**亮点：** 不必存完整采样数组，也不是“采够 N 点就认为成功”。当前模板启动校准主要平均 5000 个样本，值得补上运动拒绝、超时和明确结果。仅靠陀螺方差还不能识别所有匀速转动，均值限制及必要的加速度判据也要一起考虑。

### 02. 把安装方向与姿态算法分开

[ins.c](<../../reference templete/COD_RoboCore/01_applic/modules/ins/ins.c>) 在处理链中使用安装旋转矩阵，对陀螺和加速度统一转换后再参与后续计算。

**亮点：** 换控制板朝向时修改安装关系，而不是到处交换 yaw/pitch/roll 的下标。当前模板的多个轴索引宏只说明部分映射，不能完整表达任意安装旋转。移植时应明确传感器坐标、车体坐标、旋转顺序和正方向，并检查矩阵正交性。

### 03. 将校准、运行与状态发布分成明确阶段

同一 [ins.c](<../../reference templete/COD_RoboCore/01_applic/modules/ins/ins.c>) 有校准与正常运行阶段，也有静止条件下的在线偏置处理。

**亮点：** 上层可以知道“没有可用姿态”“正在校准”“姿态已有效”的差别。在线估计零偏需要更严格的静止窗口，不能把真实低速转动当作漂移消除，也不应未经验证直接替换现有 EKF 的偏置估计。

### 04. 加热调整有数据、模型和参数依据

[bmi088.c](<../../reference templete/COD_RoboCore/02_devices/imu/bmi088.c>)、[heater_model.py](<../../reference templete/COD_RoboCore/tools/heater_model.py>) 把实测温度、输出、供电变化和三节点热模型关联起来，比较不同环境温度与参数组合。

**亮点：** 先辨别传感器温度更新速度、热惯性和占空比，再决定控制频率和积分参数。当前模板应先记录温度、目标、实际占空比和限幅状态，并解释 CCR 与周期的关系。

**适配边界：** 参考中的 1280 ms 周期、8% 输出上限和模型结果属于其记录与假设，不能直接视为本板结论。还要检查加热函数调用频率，因为它通过调用次数累计周期。保留当前模板的无效数据、非有限值与过温保护。

### 05. 在线状态与数据快照使用同一个依据

[watchdog.h](<../../reference templete/COD_RoboCore/04_core/watchdog/watchdog.h>) 的 `watchdog_feed_data()` 同时保存数据和帧接收时刻，读取时统一计算时效；从未收到合法帧时为离线。定期巡检只报告状态变化。

**亮点：** 控制任务和日志不会各维护一套“在线”判断。尤其是接收队列积压后，应该按中断接收时间判断旧帧年龄，不能在解析时把旧帧标成刚收到。它的 API 限定在任务环境调用，不能直接搬进本项目 ISR。

### 06. CAN 中断收帧与业务处理分开

[can_rx_ring.h](<../../reference templete/COD_RoboCore/05_platform/can/can_rx_ring.h>) 提供固定容量单生产者、单消费者队列，包含丢帧计数。[dma_ring.c](<../../reference templete/COD_RoboCore/05_platform/uart/dma_ring.c>) 把 DMA 环形缓冲取数作为独立纯函数。

**亮点：** 中断只做有界工作，协议和设备处理可放到任务；队列逻辑能在电脑上测试。引入前确认每个队列的生产者数量、内存可见性、满队列策略和通知方式。DMA 的读写位置相等无法单独识别“已经被覆盖一整圈”，仍要有及时取数和溢出诊断。

### 07. 64 位时间扩展有单独的可测算法

[cycle_extend.c](<../../reference templete/COD_RoboCore/05_platform/time/cycle_extend.c>) 利用无符号差扩展硬件周期计数。

**亮点：** 长时间运行的计时与任务 dt 可以建立在同一时间服务上。约束也必须写清：两次更新之间不能漏掉完整回绕；520 MHz 下 32 位周期约 8.26 秒回绕一次。并发访问扩展状态和读取 64 位结果也要统一保护。

### 08. 电机上层接口使用物理量，协议细节在驱动中转换

[motor.h](<../../reference templete/COD_RoboCore/02_devices/motor/motor.h>)、[motor_group.c](<../../reference templete/COD_RoboCore/02_devices/motor/motor_group.c>) 将型号、总线、减速比和方向等配置，与输出轴量和底层组帧关联。

**亮点：** 控制器尽量面对统一物理量，DJI 原始电流编码和 DM 帧格式留在驱动中。借鉴时需逐型号确认力矩常数、减速器前后口径及实际支持能力；源码中 GM6020 的力矩输出能力有限，不能因为有通用接口就假定所有型号等价。

### 09. 电机“输出什么”与“如何组帧”分开

同一 [motor_group.c](<../../reference templete/COD_RoboCore/02_devices/motor/motor_group.c>) 将最终输出选择、DJI 共帧槽位以及 DM 命令间隔分段处理，并记录发送失败。

**亮点：** 每周期只集中打包一次，避免多个任务分别写同一组帧覆盖彼此。参考中还包括全车停、局部停、未更新指令清零和离线处理策略；这些是业务行为，需单独决定，不能随驱动重构自动恢复本项目此前去掉的默认控制门控。

### 10. 任务资源放在配置表中

[task_table.c](<../../reference templete/COD_RoboCore/01_applic/config/task_table.c>) 与 [app_main.c](<../../reference templete/COD_RoboCore/01_applic/system/app_main.c>) 集中描述任务入口、优先级、栈和创建过程。

**亮点：** 能一眼查看任务资源，减少各模块散落创建任务的隐含依赖。当前任务少，不必马上重构；扩展机构时可以采用小型表驱动，并明确字节与 stack word 的单位。

### 11. 仿真直接编译固件算法原文件

[MuJoCo CMakeLists.txt](<../../reference templete/COD_RoboCore/tools/mujoco/CMakeLists.txt>) 和 [pid_bridge.c](<../../reference templete/COD_RoboCore/tools/mujoco/pid_bridge.c>) 把实际 PID、底盘等源码编入主机 DLL，通过桥接和模拟平台接入仿真。

**亮点：** 仿真与实机共用实现，能验证改动是否真的作用于控制器。模型仍无法替代实机对摩擦、时延、CAN 拥塞、电源和传感器误差的验证。

### 12. 调试规则与设计依据也值得借鉴

[log.h](<../../reference templete/COD_RoboCore/04_core/log/log.h>) 支持编译期日志等级和时间戳，明确禁止 ISR 与 1 kHz 路径打印，并说明 `%f` 限制；[ARCHITECTURE.md](<../../reference templete/COD_RoboCore/docs/ARCHITECTURE.md>) 记录分层和运行约束。

**亮点：** 日志使用边界和设计理由与代码一起维护。本轮看到的是 RTT 缓冲输出，不是独立异步日志队列。参数保存、部分平台能力和若干机构目录仍有占位内容，不应把目录规划等同于已经完成的功能。

## 4. basic_framework：小型 C 模板很适合借鉴的模块接口

### 13. 电机按实例配置，不按“第几台电机”扩展驱动

[motor_def.h](<../../reference templete/frameworks/basic_framework/modules/motor/motor_def.h>)、[dji_motor.h](<../../reference templete/frameworks/basic_framework/modules/motor/DJImotor/dji_motor.h>) 用初始化结构体描述电机类型、CAN、控制环、正反向和反馈来源。

**亮点：** 新增一台设备主要增加实例配置。能把电机反馈切换为外部 IMU，也能配置速度/电流前馈。直接传反馈指针的方式仍需保证生命周期、单位、更新时效和并发一致性；通用接口不应退化成一堆难理解的裸指针。

### 14. PID 配置具名，改进环节按需启用

[controller.h](<../../reference templete/frameworks/basic_framework/modules/algorithm/controller.h>) 与 [controller.c](<../../reference templete/frameworks/basic_framework/modules/algorithm/controller.c>) 实现梯形积分、积分限制、微分先行、滤波等环节。

**亮点：** 可以先借鉴具名配置，再独立评估每种算法。不要一次启用所有选项。源码中部分辅助函数使用静态临时变量，多任务并发调用时需要审查；位置式参数、采样周期和输出单位也必须与当前 PID 区分。新接口不能把旧的 Ki/Kd 原值不变地解释为连续时间参数。

### 15. 消息中心明确“谁发命令，谁报反馈”

[message_center.c](<../../reference templete/frameworks/basic_framework/modules/message_center/message_center.c>) 按话题注册发布者与订阅者，订阅者有各自消息队列，满时丢弃最旧项。

**亮点：** 上层指令与底盘/云台反馈的数据边界清楚，不必互相包含业务头文件。实际实现存在注册期堆分配，未见完整并发保护；适合借鉴接口和队列策略，当前模板可先采用固定容量、明确类型的消息接口。最新状态与不可丢失事件应使用不同的积压处理方式。

### 16. 设备离线检测可登记实例与回调

[daemon.c](<../../reference templete/frameworks/basic_framework/modules/daemon/daemon.c>) 用 owner 指针定位具体设备，回调不必只针对设备类别写死。

**亮点：** 两台同类设备可以分别诊断。但其倒计数依赖调度周期，注册容量和分配失败处理不足，`temp_count` 初始化还被后续赋值覆盖。不建议替换本项目已有时间戳检测；借鉴登记和报告机制即可。

## 5. StandardRobotpp：车型配置与完整工具链的价值

### 17. 按车型保存参数集

[robot_param.h](<../../reference templete/frameworks/StandardRobotpp/application/robot_param.h>) 选择具体车型参数文件，并配置底盘、云台、输入链路、IMU 安装等。

**亮点：** 把“这台车装了什么”集中描述。当前可以先区分公共默认配置和机器人参数，不必立即引入复杂配置系统。参考中大量宏和 `__` 前缀不需要照搬，也要避免一个车型参数文件悄悄改变无关功能。

### 18. 多厂家电机与多机构作为扩展样本

[robot_cmd 目录](<../../reference templete/frameworks/StandardRobotpp/application/robot_cmd>)、[chassis 目录](<../../reference templete/frameworks/StandardRobotpp/application/chassis>) 提供不同厂商的命令处理和多种底盘文件。

**亮点：** 以后接 LK、Cybergear、舵机或不同底盘时，可以直接找到协议和组织方式的比较样本。README 的所有能力不能一概当作成熟功能；选定设备后仍要逐个核查型号、反馈布局、驱动版本和实际调用路径。

### 19. 测试信号模块让调参更可重复

[signal_generator.c](<../../reference templete/frameworks/StandardRobotpp/components/support/signal_generator.c>) 提供正弦、阶跃、斜坡、脉冲和锯齿。

**亮点：** 同一幅度和周期的输入可用于比较 PID、滤波及功率限制。更适合本项目的版本应显式输入时间，避免依赖 HAL；检查零周期、起止时间相等、tick 回绕，并明确斜坡结束后是保持终值还是回初值。参考斜坡实现结束后回到初值，不是通常期望的持续到终值。

### 20. 通信按消息类别组织，并有发送节拍

[communication.c](<../../reference templete/frameworks/StandardRobotpp/application/communication/communication.c>) 将遥控、云台等消息分别初始化和定时发送，配合 CRC 与接收存储。

**亮点：** “发什么、多久发一次、多久算过期”可以逐项描述。当前模板 USB 主要提供原始字节通道，后续应用协议值得引入这张消息表；不必复制复杂宏拼接。

### 21. 数据交换中心的方向正确，实现要重新设计

[data_exchange.c](<../../reference templete/frameworks/StandardRobotpp/application/assist/data_exchange.c>) 按名字发布数据地址、订阅时返回地址。

**亮点：** 减少业务模块互相依赖。它与 basic_framework 的“每订阅者拷贝队列”不是同一种语义：这里共享的是指针。源码硬编码拷贝 4 字节指针、固定长度拷贝名称且未见完整并发保护；可以借鉴集中登记思路，不能把它当作可靠快照服务直接复制。

## 6. UIML：配置、服务依赖与可交互调参

### 22. 主动服务与被动工具分开

[system README](<../../reference templete/frameworks/UIML/system/README.md>)、[manager.cpp](<../../reference templete/frameworks/UIML/system/manager.cpp>) 与服务目录展示了任务型服务和普通工具的组织方式。

**亮点：** 模块不因存在就必须创建线程。适合当前模板的是明确调用上下文和资源归属，而不是把每个驱动都变成一个任务。

### 23. 启动依赖显式化

[dependency.cpp](<../../reference templete/frameworks/UIML/system/dependency.cpp>) 使用依赖位图及任务挂起/恢复，管理服务启动先后。

**亮点：** “IMU 准备好之后才开始依赖它的服务”可描述为依赖，而不是延时猜测。当前也可以用简单初始化状态表达；若采用等待机制，要有超时、失败原因与循环依赖检查，不能让某个设备失败导致任务永久无声等待。部分清理逻辑仍标有 TODO。

### 24. 配置同时描述硬件、安装和控制参数

[config_yaml.cpp](<../../reference templete/frameworks/UIML/example/config_yaml.cpp>) 示例集中描述电机型号/ID/总线、PID、IMU 朝向和服务周期。

**亮点：** 配置能接近装配清单。当前项目优先考虑具名 C 结构体或构建期生成；运行时 YAML 解析的内存、错误处理和启动成本需要单独评估。

### 25. SoftBus 同时提供广播和请求式调用

[SoftBus README](<../../reference templete/frameworks/UIML/softbus/README.md>)、[softbus.c](<../../reference templete/frameworks/UIML/softbus/softbus.c>) 支持话题广播、远程函数、绑定上下文以及预解析的快速句柄。

**亮点：** 状态广播和“查询/修改一个参数”的语义分开；初始化时解析名字，运行时用句柄减少查询成本。实际广播直接调用订阅回调，慢回调会阻塞发布者，它不是自动异步消息队列。还需要控制回调重入、指针有效期和注册期分配。

### 26. 命令行查询和调参可以很轻量

[pidcmd.cpp](<../../reference templete/frameworks/UIML/services/shell/cmd/pidcmd.cpp>) 支持列举、查询、设置具名 PID 参数；[gyrocalibrate.cpp](<../../reference templete/frameworks/UIML/services/shell/cmd/gyrocalibrate.cpp>) 展示校准命令入口。

**亮点：** 不必每次改参数都重编译。可先做只读状态查询，再增加校验、整组更新和回读；运行时改值与断电保存应区分。校准命令中 `argc == 2` 时使用 `argv[2]`，是需要修正的具体参数下标问题，不能直接作为可靠工具移植。

### 27. 故障报告带服务上下文

[crash.cpp](<../../reference templete/frameworks/UIML/system/crash.cpp>) 记录服务名、原因和参数，并发布停止事件。

**亮点：** 故障不是只留下一个死循环。适合借鉴“故障原因可定位”和结构化记录。故障状态下再调用复杂消息总线、printf 或在关中断后调用服务，不一定可靠；普通服务异常与 HardFault 也应使用不同处理路径。

## 7. Taproot：未来 C++ 方向最值得研究的设计

### 28. 动作通过子系统资源声明避免互相抢控制权

[command_scheduler.cpp](<../../reference templete/frameworks/taproot/src/tap/control/command_scheduler.cpp>) 的 `addCommand()` 检查注册与需求位图，新命令会结束占用冲突子系统的命令；结束时调用 `end(interrupted)`。

**亮点：** 手动、自动瞄准、回中等动作无需各自在任务里不断覆盖同一个目标。完整移植涉及 modm、时钟、设备接口和 C++ 构建，规模很大；当前可先借鉴“唯一输出归属”和进入/执行/退出生命周期。

### 29. 条件约束与动作本身分开

[command_governor_interface.hpp](<../../reference templete/frameworks/taproot/src/tap/control/governor/command_governor_interface.hpp>) 提供初始化、是否允许开始、是否结束的约束接口。

**亮点：** “动作怎么执行”和“何时允许执行”可以独立测试。例如发射动作可组合摩擦轮状态、热量等条件，但是否启用这些条件属于具体车辆配置，不应无条件加入通用模板。

### 30. 堵转判断关注持续时间，解卡有完整动作过程

[setpoint_continuous_jam_checker.hpp](<../../reference templete/frameworks/taproot/src/tap/control/setpoint/algorithms/setpoint_continuous_jam_checker.hpp>) 以持续超差判断卡滞；[unjam_integral_command.cpp](<../../reference templete/frameworks/taproot/src/tap/control/setpoint/commands/unjam_integral_command.cpp>) 有反转、正转、位移条件、超时和循环次数。

**亮点：** 比若干任务周期计数和一个反转标志更易读、易测试。恢复动作还应有重试上限和故障结果，不能只要卡住就无限重试。

### 31. 周期角度是独立数学概念

[wrapped_float.hpp](<../../reference templete/frameworks/taproot/src/tap/algorithms/wrapped_float.hpp>) 区分周期范围内的角度与展开值，提供最短差等操作。

**亮点：** 集中解决 ±180°/0～360° 和多圈角度，减少各业务重复 if。当前 C 代码可以先采用少量明确函数，不要求为了这个能力全部改成 C++。边界区间及恰好 180° 时的方向约定必须统一。

### 32. 低频反馈与高频控制之间可使用预测器

[linear_interpolation_predictor_wrapped.cpp](<../../reference templete/frameworks/taproot/src/tap/algorithms/linear_interpolation_predictor_wrapped.cpp>) 根据相邻更新的周期角度最短差估算变化率。

**亮点：** 比一直保持上一帧更适合部分低频反馈场景。外推必须限制最长有效时间，不能掩盖掉线；参考用 `currTime <= lastUpdateCallTime` 处理时间顺序，直接移植时还需审查 tick 回绕与首帧初始化。

### 33. 多传感器回退有可替换接口

[fallback_encoder.hpp](<../../reference templete/frameworks/taproot/src/tap/communication/sensors/encoder/fallback_encoder.hpp>) 优先使用主编码器，否则对可用备份编码器求平均。

**亮点：** 传感器质量和在线状态可以与控制器解耦。源码在全部无效时返回 0，不能把这个 0 当成可信位置；坐标对齐、偏置同步与有效标志应和数值一起传递。

### 34. PID 显式 dt，并允许使用外部微分反馈

[smooth_pid.cpp](<../../reference templete/frameworks/taproot/src/tap/algorithms/smooth_pid.cpp>) 支持误差、误差变化率和 dt，具备滤波、限幅与抗饱和选项。

**亮点：** 可直接使用陀螺反馈改善角度环，避免对跳变设定值做微分。其 dt 单位、微分符号和抗饱和实现需要按接口核对；“包含抗饱和”不代表对任何执行器限幅都自动正确。

### 35. 坐标变换与里程计按接口组合

[transform.hpp](<../../reference templete/frameworks/taproot/src/tap/algorithms/transforms/transform.hpp>) 表达坐标系间位移和旋转；[odometry_2d_tracker.cpp](<../../reference templete/frameworks/taproot/src/tap/algorithms/odometry/odometry_2d_tracker.cpp>) 分离位移观测和朝向观测。

**亮点：** 对以后云台、底盘、相机和 ROS2 的坐标关系很有帮助。需要连同旋转顺序、坐标系定义和失效语义理解，而不是只复制矩阵公式。

### 36. 执行耗时和测试是框架的一部分

[profiler.hpp](<../../reference templete/frameworks/taproot/src/tap/architecture/profiler.hpp>) 记录执行耗时；[test 目录](<../../reference templete/frameworks/taproot/test>) 覆盖调度、驱动和算法；[CI 配置](<../../reference templete/frameworks/taproot/.gitlab-ci.yml>) 包含检查、生成测试工程和多目标构建。

**亮点：** 不只关心控制输出，还关注资源冲突、异常输入和构建一致性。当前可先记录任务最大耗时、周期抖动、队列峰值和丢包数。参考 profiler 使用动态容器，不宜原样塞进实时路径；其强制测试格式化规则也不适用于本项目已确认的 `tests/` 约定。

## 8. RPL：协议不必是巨大 switch 加散落的结构体

### 37. 协议元信息与业务数据集中定义

[PacketTraits.hpp](<../../reference templete/libraries/rpl/include/RPL/Meta/PacketTraits.hpp>) 将命令、协议格式等变成类型特征；[RoboMaster packets](<../../reference templete/libraries/rpl/include/RPL/Packets/RoboMaster>) 按消息拆分。

**亮点：** 新增消息时能集中检查标识、长度和序列化规则。当前 C 工程也可用描述表实现一部分收益，不必立即引入模板库。未来直接采用 RPL 需要验证 GCC/Keil AC6 的 C++20 支持范围和实际实例化结果；当前 CMake 自动收集仍主要针对 `.c`。

### 38. 流式解析支持分段缓冲与重新同步

[Parser.hpp](<../../reference templete/libraries/rpl/include/RPL/Parser.hpp>) 配合 [BipBuffer.hpp](<../../reference templete/libraries/rpl/include/RPL/Containers/BipBuffer.hpp>)，处理帧头搜索、CRC 和跨段数据。

**亮点：** 把 UART/USB 分包、粘包与协议解码分开。当前裁判解析已经有流处理能力，值得对照边界和测试，而不是只为替换而替换。部分 hook 场景会拷贝临时负载，“零拷贝”不是所有路径都成立。

### 39. 根据消息集合计算静态存储

[MemoryPool.hpp](<../../reference templete/libraries/rpl/include/RPL/Containers/MemoryPool.hpp>) 使用编译期大小与对齐信息建立固定存储。

**亮点：** 已知协议集合可以避免运行时分配，并在编译时知道存储成本。采用类似方案时仍要评估栈空间、DMA 可访问区域和最大帧长，不能只看是否用了 malloc。

### 40. ACK、健康检测可作为独立策略

[AckManager.hpp](<../../reference templete/libraries/rpl/include/RPL/Utils/AckManager.hpp>)、[ConnectionMonitor.hpp](<../../reference templete/libraries/rpl/include/RPL/Utils/ConnectionMonitor.hpp>) 把请求确认与接收健康分开。

**亮点：** 参数设置等低频命令可有序号、超时和确认，连续控制流则不必每帧等待 ACK。参考的 `wait_ack()` 是忙等，不适合直接放进控制任务；固定 256 项的请求槽位需要处理序号复用。时间监测初始时间为 0，还应补“曾收到合法帧”状态，避免上电短时间误报在线。

### 41. 并发机制和性能结论要连同条件阅读

[Deserializer.hpp](<../../reference templete/libraries/rpl/include/RPL/Deserializer.hpp>) 与 [CompilerBarrier.hpp](<../../reference templete/libraries/rpl/include/RPL/Utils/CompilerBarrier.hpp>) 使用版本/屏障等机制，并提供原子相关选项。

**亮点：** 发布数据与读取快照的并发模型被显式考虑。但编译器屏障不是 CPU 内存屏障，也不解决全部 C++ 数据竞争和 H7 Cache/DMA 一致性问题。其文档中的 x86 与 QEMU Cortex-M3 基准不能直接当成 MC02 的时间和 RAM 结果。

### 42. 协议测试比只测正常帧更有价值

[tests 目录](<../../reference templete/libraries/rpl/tests>) 包含解析、端序、位字段、噪声、混合帧和集成方向；[scripts 目录](<../../reference templete/libraries/rpl/scripts>) 也提供单头文件合并等分发工具。

**亮点：** 当前应优先补帧头被截断、长度错误、CRC 错误、错帧后恢复、跨缓冲边界和重复序号等测试。分发工具有助于后续作为可选库管理；不必为了移植而先把项目变成单文件。

## 9. XRobot：配置生成比运行时复杂度更适合当前阶段

### 43. 从配置生成静态 C++ 装配代码

[GenerateMain.py](<../../reference templete/frameworks/XRobot/src/xrobot/GenerateMain.py>) 解析模块清单和配置，处理实例引用、嵌套数据并生成初始化代码及常量。

**亮点：** 可让配置接近硬件装配，又不必让 MCU 在运行时解析 YAML。对当前模板，先统一 C 结构体；配置规模足够大时再考虑生成器。生成结果应可审阅、可重复生成，错误必须能定位回具体配置项。

### 44. 模块有清单、依赖和脚手架

[InitModule.py](<../../reference templete/frameworks/XRobot/src/xrobot/InitModule.py>) 递归处理模块依赖，报告已知版本冲突；[ModuleCreator.py](<../../reference templete/frameworks/XRobot/src/xrobot/ModuleCreator.py>) 提供模块创建入口。

**亮点：** 以后多个项目共享驱动时，可以管理“使用哪个版本、依赖谁”。本地实现会执行 Git 更新，未锁版本时还会选择默认分支；依赖从未指定版本变为指定版本的路径也值得检查。不应把它当作已经具备完整锁文件语义的可复现包管理器直接运行到现有工程。

## 10. OmniInfantry 与队内哨兵：从完整车辆提取业务设计

### 45. 多输入来源在控制层统一，不止是增加遥控器宏

[Keyboard.c](<../../reference templete/OmniInfantry/Gimbal/Components/Device/Src/Keyboard.c>) 根据遥控、图传及其他链路状态选择输入。

**亮点：** 后续支持更多遥控器，应区分“协议解码”和“输入来源选择”：DBUS/SBUS 等解码为统一通道/开关/键鼠数据；控制层再选择来源并映射为车体命令。当前已改成协议编号，只解决编译期选择的一部分，尚不等于完成多来源输入架构。切源时要定义优先级、手动夺回、旧指令清除和边沿按键状态。

### 46. 自瞄补偿显式考虑整条时延链

[api_trajectory.c](<../../reference templete/OmniInfantry/Gimbal/Application/API/Src/api_trajectory.c>)、[api_trajectory.h](<../../reference templete/OmniInfantry/Gimbal/Application/API/Inc/api_trajectory.h>) 包含任务时延、附加时延、飞行时间、目标运动和相机偏置。

**亮点：** 发射时刻的目标位置与收到数据时的位置不同。当前模板若要启用自瞄，应先确定协议时间、坐标系和目标状态，再适配模型；检查时间单位、弹速边界、失去目标、异常距离和求解失败。文件注明参考 rm_auto_aim，追溯来源时还应保留这层关系。

### 47. 新控制算法可作为实验模块，而不是默认替换 PID

[SMC.c](<../../reference templete/OmniInfantry/Gimbal/Components/Controller/Src/SMC.c>) 提供滑模控制实验实现。

**亮点：** 展示角度与角速度反馈结合、边界层饱和函数和输出限制。其参考差分没有显式除以 dt，物理量与离散周期需要重新整理。值得作为对比实验，不能仅因“算法更高级”就判断效果优于现有 PID。

### 48. 舵轮最短转向与驱动反转是可独立测试的算法

[哨兵 Control_Task.c](<../../reference templete/rmcod2026_-sentry/chassis/COD_H7_Template/Task/Src/Control_Task.c>) 包含轮向计算、角度归一化、超过 90° 后翻转方向等处理。[Omni 底盘任务](<../../reference templete/OmniInfantry/Chassis/Application/Tasks/Src/Chassis_Task.c>) 也可参考跟随与旋转模式。

**亮点：** 从大任务文件抽出纯运动学，比复制整段业务更适合模板。需测试零速度时保持轮向、±90° 附近抖动、轮速与角度同步、零点校准及几何单位。现有重复角度判断和任务内魔法数不值得照搬。

### 49. 热量、射速、对准与解卡是不同的决策

[Shoot.c](<../../reference templete/rmcod2026_-sentry/gimbal/Task/Src/Shoot.c>)、[哨兵 Control_Task.c](<../../reference templete/rmcod2026_-sentry/chassis/COD_H7_Template/Task/Src/Control_Task.c>) 能看到热量估算、对准范围、堵转反转和射速相关逻辑。

**亮点：** 完整车辆需要分别管理这些条件，最后形成一个明确的发射决策；可结合 Taproot 的动作/约束拆分方式重新组织。参考中按周期计数、硬编码尺寸和阈值较多，且部分表达式需要审查，不能据函数名认定行为正确或已经适配当前规则。

### 50. 双板职责与板间协议要一起设计

[CONTEXT.md](<../../reference templete/rmcod2026_-sentry/CONTEXT.md>) 描述底盘/云台板的任务、电机和板间 FDCAN 分工。

**亮点：** 拆板不只是把某个任务搬走，还要确定命令归属、状态反馈、坐标口径、帧周期和失联行为。它与本项目同为 MC02，硬件配置更容易对照；实际车辆的 CAN ID、设备数量和模式不应变成模板默认值。

## 11. RM2024-PowerModule：最值得单独研究的控制专题

### 51. 用机械功与损耗模型预测功率

[PowerController.cpp](<../../reference templete/hardware/RM2024-PowerModule/Mecanum_and_Omni/PowerController.cpp>)、[SGPowerLimitator.hpp](<../../reference templete/hardware/RM2024-PowerModule/SteeringGear/SGPowerLimitator.hpp>) 使用机械功和速度/力矩损耗项构建模型。

**亮点：** 能解释同样电流在不同转速下的功耗差别，比只把总电流乘一个系数更有物理意义。不同工程用的速度损耗项不完全相同；必须按本车数据验证，力矩、电流、减速比、测量点要统一，系数不能跨型号直接搬用。

### 52. 功率受限时在各轮之间有目的地分配

同一 [PowerController.cpp](<../../reference templete/hardware/RM2024-PowerModule/Mecanum_and_Omni/PowerController.cpp>) 结合跟踪误差和功率比例分配额度，再解二次关系得到受限输出，并处理部分回馈功率情况。

**亮点：** 比所有轮子简单等比缩小更能兼顾控制目标。落地必须检查零总误差、零总功率、系数趋零、负判别式、根的选择、限幅及转矩方向，并评估是否改变车体运动方向。

### 53. 在线 RLS 只使用可信测量

该文件的 `powerDaemon()` 实际调用 `rls.update()`，区分电容/裁判测量是否可用，设置低功率死区，并限制拟合参数下界。

**亮点：** 不是“有 RLS 库就每周期更新”，而是先判数据是否可用于辨识。还需要激励、时间对齐、滤波时延、异常值和收敛监测。相比之下，[Omni PowerCtrl.c](<../../reference templete/OmniInfantry/Chassis/Application/Tasks/Src/PowerCtrl.c>) 中看到的 `RLS_Update()` 被注释掉，不能把它记为已经工作的在线辨识。

### 54. 能量外环与瞬时功率限制分开

`powerDaemon()` 根据电容能量或裁判缓冲调整预算，分别处理测量失联，再由瞬时分配器限制电机输出。

**亮点：** 功率上限可以随剩余能量变化，并有单独的预测/实际功率观测。这属于完整车辆控制专题，需按实际超容与规则适配。源码中部分能量积分先做整数 tick 除法再转浮点，短周期可能得到 0，直接移植前必须修正；2024 年规则常量也不能直接用于新赛季。

## 12. 上位机与 ROS2：让模板能被观察、被记录、被集成

### 55. 具名调试量减少固件与绘图工具反复配对

[data_procecss.py](<../../reference templete/integrations/Serial_Port_Assistant/lib/data_procecss.py>) 解析带名称、类型和值的调试数据；[Page_Debug.py](<../../reference templete/integrations/Serial_Port_Assistant/Page_Debug.py>) 自动列出变量并绘图。

**亮点：** 加一个温度、PID 输出或功率误差时，不必固定把它放到“曲线第 3 路”。适合当前 USB 字节通道上增加可选调试协议。高频数据可先登记名称和 ID，再只发 ID/值，避免每帧重复长字符串。

### 56. 保存曲线，让调参结果能复查

同一 [Page_Debug.py](<../../reference templete/integrations/Serial_Port_Assistant/Page_Debug.py>) 支持选择变量、周期刷新与导出 XLSX；[TASK_Monitor.py](<../../reference templete/integrations/Serial_Port_Assistant/TASK_Monitor.py>) 限制部分历史长度并监控任务活动。

**亮点：** 温度爬升、阶跃超调、辨识数据能留下记录。当前应把固件时间、单位、配置与采样率一并保存，并区分绘图抽样和原始记录。实际这个页面使用 Tkinter；不要仅凭依赖或说明把整个项目认作 PyQt 应用。共享列表和数据容器的线程模型也需审查。

### 57. ROS2 桥接把串口协议与 ROS 业务分开

[standard_robot_pp_ros2.cpp](<../../reference templete/integrations/standard_robot_pp_ros2/src/standard_robot_pp_ros2.cpp>) 发布 IMU、关节、底盘和裁判状态，订阅速度、云台和射击等命令，并有串口保护/重连处理；[配置文件](<../../reference templete/integrations/standard_robot_pp_ros2/config/standard_robot_pp_ros2.yaml>) 集中设置串口参数。

**亮点：** 未来导航和自瞄接入有现成边界参考。当前不必为调一个 PID 引入 ROS2，先把 MCU 应用协议定清楚即可。收到包使用 `now()` 填 IMU 时间戳不等于 MCU 与 ROS 时钟同步；坐标、时间和过期命令仍需单独设计。

### 58. 固件、调试助手、ROS2 共享协议定义的收益最大

[packet_typedef.hpp](<../../reference templete/integrations/standard_robot_pp_ros2/include/standard_robot_pp_ros2/packet_typedef.hpp>) 与上位机的数据处理对应同一类消息体系。

**亮点：** 真正应借鉴的是整条工具链的契约：消息标识、长度、端序、单位、时间和版本保持一致。后续可以由一份描述生成 C、Python 和 C++ 定义，并用同一组黄金报文测试三端；本轮未发现可直接认定为三端统一生成的完整实现，这是对本项目的建议。

## 13. 原始 cod_-h7_-template：保留简单链路，避免重复移植

### 59. 最小闭环示例有教学和排错价值

[Control_Task.c](<../../reference templete/cod_-h7_-template/Application/Task/Src/Control_Task.c>) 清楚展示测量、目标、轨迹限制、PID 和输出这条链；[INS_Task.c](<../../reference templete/cod_-h7_-template/Application/Task/Src/INS_Task.c>) 则是当前姿态相关模块的同源参考。

**亮点：** 学习时可以沿一条简单路径追到底，而不是先理解完整框架。当前模板已继承和改进了其中不少内容，不能再把轨迹限制、EKF、基础滤波或设备驱动全部算作“新发现待移植”。旧版固定周期假设、串口调试发送和加热参数只作为对照，不应覆盖当前已经修复的处理。

## 14. 不建议整套照搬的内容

1. **目录层数。** 六层框架适合其工程规模，本模板没有必要为了外观一致搬目录。
2. **全部安全与控制门控。** 全车停、子系统停、离线输出与命令过期策略应单独审阅，尊重本项目既有选择。
3. **动态消息总线的完整实现。** 可先用具名、固定容量的 C 接口；同步回调、共享指针和队列是三种不同语义。
4. **所有 PID 优化同时开启。** 先明确单位、周期、饱和位置和现有参数语义，再做单项比较。
5. **外项目热控与功率常数。** 板级热惯性、电池/电容、电机和比赛规则都可能不同。
6. **高级算法直接替换。** 滑模、自适应、预测和传感器回退需要数据与失效边界，不由名称决定优劣。
7. **从 README 推断完成度。** 注释掉的 RLS、空目录、TODO 与演示代码应单独标记。
8. **宣称线程安全或零拷贝。** 必须限定调用模型、内存区域和实际路径。
9. **把未调用代码视作垃圾。** 本项目已明确保留未来 C++ 支持及暂未使用函数，本轮也不提出自动删除。

## 15. 许可证与来源记录

以下只是本地文件核对，复用时仍需保留具体文件的作者和许可证，嵌套第三方库不一定沿用根许可证。

| 项目 | 本地许可线索 | 对后续复用的含义 |
| --- | --- | --- |
| cod_-h7_-template、COD_RoboCore、basic_framework、StandardRobotpp、Serial_Port_Assistant | 根 LICENSE 为 MIT | 保留许可与版权；检查具体文件是否另有来源 |
| UIML | 根 LICENSE 为 GPL v3 文本 | 直接并入发布工程前确认适用条款与发布方式 |
| Taproot | COPYING 与源文件说明 GPL v3 或更高版本 | 同时核对 modm 等嵌套组件的许可 |
| XRobot、standard_robot_pp_ros2 | Apache 2.0 | 核对许可、声明和修改标记要求 |
| RPL | 根 LICENSE 为 ISC 风格授权文本 | 保留原文；不要擅自将它标成 MIT |
| OmniInfantry、RM2024-PowerModule | 本轮未找到根 LICENSE | 可以研究设计，直接复制前需确认具体授权 |
| rmcod2026_-sentry | 根未见 LICENSE，gimbal 子目录存在 MIT LICENSE | 不据此推断整个仓库的所有内容都属于 MIT |

## 16. 后续如何逐项决策

建议先讨论 01、02、04、05、13、14、55、56：它们分别对应近期关心的 IMU/加热、遥控与设备扩展、可读性和调试体验，收益比整套框架迁移更直接。

每次选一项，先明确要解决的问题、接口变化和验收方式，再实施。功能变化与命名/排版调整分开；涉及现有规范冲突或默认行为变化时，先列出具体差异确认。

本轮没有编译或运行参考项目；文档中的源码链接与本地路径会进行存在性检查。上板效果、性能、算法精度与整车稳定性仍需在选定方案后验证。
