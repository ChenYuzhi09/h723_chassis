# 四轮全向底盘

下板从 CAN1 接收上板的遥控数据。左杆按云台朝向平移，右杆由上板用于云台控制。跟随档让车头对齐云台，小陀螺档按设定转速旋转。底盘控制周期为 1 ms。拨杆组合、CAN 报文和 Watch 入口见[上下板联调说明](gimbal_chassis_link.md)。

## 本车 CAN3 四轮通信迁移（2026-11-16）

四轮控制帧改由 CAN3 发送：`0x200`、标准数据帧、8 字节、经典 CAN、BRS 关闭。反馈 `0x201～0x204` 只从 CAN3 分发到四个底盘电机；CAN1 / CAN2 上相同 ID 的帧不会更新底盘反馈。轮序、运动学、PID 和输出周期保持原样。CAN2 达妙示例代码保留，但发送入口已注释，整车其余接口继续逐项适配。

CAN3 接收先校验标准数据帧、8 字节及经典 CAN 格式，拒绝异常帧后才解析电机反馈；保留 64 字节接收缓冲以容纳 HAL 在校验前写入的数据。原 CAN1 通用报文对象保留，不再由底盘发送函数使用。

验证：全部 55 项正式主机用例通过，GCC ARM Debug / Release 均构建通过，产物分别在 `tmp/can3_migration_20261116/firmware-debug/dm_mc02.elf` 与 `firmware-release/dm_mc02.elf`。尚未烧录或验证实车通信。

CubeMX 配置同步已完成。按用户要求直接使用本机 STM32CubeMX 6.18.1 的脚本接口，在独立副本中分别生成原配置和候选配置；两次均返回生成 `OK`、退出码 0。两份结果之间只有 `dm_mc02.ioc` 的 `FDCAN3.FrameFormat` 与生成的 `Core/Src/fdcan.c` 对应赋值发生变化，均由 `FDCAN_FRAME_FD_BRS` 改为 `FDCAN_FRAME_CLASSIC`，已合入本车工程。CAN3 仍为 1 Mbit/s，原引脚、消息 RAM 分配和接收缓冲容量保持原样。

原配置重新生成时，C/H 源码与备份一致；`.mxproject` 元数据和 CMake 片段排版存在差异，这两部分保留原工程内容。生成后 GCC ARM Debug / Release 构建、7 项控制与通信回归和 Keil 工程同步检查通过；没有烧录或进行实车通信验证。新固件在 `tmp/can3_cubemx_20261116/Debug/dm_mc02.elf` 和 `Release/dm_mc02.elf`，生成日志、差异审查和构建日志保存在同一记录目录。此前工具失败的诊断仍保留在 `tmp/can3_migration_20261116/`。

## 底盘模块拆分（2026-11-05）

`User/App/Module/chassis.c/.h` 负责底盘状态、拨杆模式、IMU 航向保持、世界坐标转换、四轮解算与速度 PID。公开状态为 `Chassis chassis`，调试观察由原 `control_info` 改为 `chassis`。

`control_task.c` 只保留 1 ms 任务循环：初始化 `chassis_init()`，每周期读取遥控器快照，调用 `chassis_update(&snapshot)` 并发送 VOFA。CAN 任务从 `chassis.output` 获取电流，故障处理同步清零该输出；电机协议仍由 `motor.c/.h` 负责。本次保持原控制计算、执行顺序与参数（包括当前小陀螺角速度 6 rad/s）。

CMake 自动收集新源码；Keil 同步后在 Module 分组显示 `chassis.c/.h`。正式主机测试 52/52 通过，DT7/AT9S 均覆盖新公开接口的完整周期、调用方快照、反馈读取、PID 输出与失能清零；GCC ARM Debug 构建通过，Keil AC6 6.22 编译 0 errors / 0 warnings。未烧录或进行本轮实车验证。

## 历史记录：小陀螺世界坐标平移（2026-11-03）

双上时左杆输入解释为固定世界速度：世界 +X 对应 IMU yaw=0 的车头方向，+Y 为该方向的左方。每周期按当前航向转换到车体：`vx_body = cos(yaw)*vx_world + sin(yaw)*vy_world`，`vy_body = -sin(yaw)*vx_world + cos(yaw)*vy_world`，再叠加旋转并分配四轮速度。持续推向同一摇杆方向时，平移方向不随车身旋转；进入或退出小陀螺不会重置世界坐标零方向。正常模式仍按车体坐标平移。

世界参考沿用 INS 的零航向（上电姿态初始化方向），不是磁北或场地绝对定位。六轴 IMU 长期航向漂移也会使平移方向逐渐漂移。小陀螺现在与正常模式一样要求有效、新鲜且有限的 IMU 数据；无效或达到 50 ms 超时则失能、四路电流清零并清除速度 PID，数据恢复后按拨杆重新进入模式。`chassis.target.vx_m_s/vy_m_s` 保存转换后的车体速度。

新增回归覆盖世界前后左右和斜向输入、0/±90/180/360° 航向、四轮目标反解、±pi 跨界、模式切换不重置世界方向，以及小陀螺 IMU 异常、超时和时钟回绕。2026-11-03：DT7/AT9S 两个控制测试通过（`build/chassis_modes_20261102/host`），GCC ARM Debug 构建通过，固件产物为 `build/chassis_modes_20261102/firmware/dm_mc02.elf`。尚未烧录或实车验证。

## 历史记录：IMU 航向保持（2026-11-02）

正常模式且右杆回中时，以当前 IMU yaw 捕获参考方向。前后、左右或斜向平移共用这个方向，偏转时自动加入旋转纠偏；停止平移后仍保持车头方向。手动转向期间释放锁定，右杆回中时重新捕获；小陀螺释放锁定，退出并回到正常模式后捕获新方向。双下或不同挡清除参考，不会重新使能后回拉到旧方向。

控制使用按安装轴映射的 `ins_info.control.angle_rad.yaw`（rad）和 `ins_info.imu.gyro_rad_s[IMU_GYRO_INDEX_YAW]`（rad/s），以关中断短快照保证同一任务发布的数据。新增 `ins_info.last_update_ms` 在完整姿态发布末尾更新；正常模式要求 `valid=true`、角度/角速度有限且最近更新小于 50 ms，否则底盘失能并清空速度 PID。有效数据恢复后重新捕获参考。小陀螺仍使用开环旋转指令，不受航向保持约束。

外环为 `wz = 2.0 × 最短圆周角误差 − 0.15 × yaw角速度`，修正限幅 ±0.6 rad/s，无积分；以上均为初始调试值。参数集中在 `chassis.c` 的 `CHASSIS_HEADING_*`。`CHASSIS_IMU_YAW_DIRECTION=1` 假设 IMU Z 正向为车体俯视逆时针，倒装时需实测设置 -1。主机测试只验证软件反馈符号，不能替代真实转向执行器和 IMU 安装方向验证；首次下载后架空/低速核对右杆转向、IMU yaw 正向以及纠偏方向。

调试观察：`chassis.heading.active/reference_rad/error_rad`、`measure.yaw_rad/yaw_rate_rad_s/imu_valid`、`target.wz_rad_s`。六轴 IMU 航向仍有长期漂移；这里保持的是车头方向，不能测量或纠正轮子打滑导致的位置侧移。正常模式平移为车体坐标，小陀螺平移为上述世界坐标。

本轮验证：正式主机 52/52 通过，包含正负偏转、阻尼与限幅、±pi 跨界、手动转向释放、模式切换、无效/非有限/陈旧 IMU 及毫秒时钟回绕；GCC ARM Debug 构建通过，Keil AC6 0 errors / 0 warnings。尚未烧录或完成实车纠偏验收。

## 历史记录：拨杆模式（2026-11-02）

| 左拨杆 | 右拨杆 | 底盘行为 |
| --- | --- | --- |
| 下 | 下 | 失能，四路电流指令为零并清除速度 PID 状态 |
| 中 | 中 | 正常：左杆平移，右杆左右旋转 |
| 上 | 上 | 小陀螺：固定逆时针旋转，左杆按世界坐标平移，右杆无命令 |
| 其余组合或非法位置 | | 失能 |

控制结构初始化为失能，收到拨杆值后立即按上表选择模式，没有额外的上电解锁序列。DT7 为默认协议，M3508/C620 轮序见下文。失能仍发送 CAN 零电流帧，不是断开电源，也不是零速闭环刹车；正常模式摇杆回中仍由速度环制动。失能逻辑仅作用于四路底盘 DJI 电机，CAN2 达妙示例不受此拨杆控制。

用户提供中心到轮心距离为 0.30 m。当前正常满杆角速度为 3 rad/s，小陀螺角速度为 4 rad/s，分别由 `CHASSIS_MAX_YAW_RATE_RAD_S` 和 `CHASSIS_SPIN_RATE_RAD_S` 配置。小陀螺持续向前推杆时沿 IMU 世界 +X 平移。

## 轮序与参数

四个普通全向轮位于正方形四角，驱动方向与车体轴呈 45°，沿外接圆切线。CAN3 ID 1～4（反馈 0x201～0x204）对应左后、左前、右前、右后，控制帧为经典 CAN 标准数据帧 `0x200`，8 字节，BRS 关闭。俯视各轮沿逆时针切线运动定义为正。电机正转与此相反时，在 `chassis.c` 的 `motor_direction[]` 中将对应项改为 -1。

`User/App/Module/chassis.c` 顶部集中配置：轮半径 0.076 m、M3508 减速比 3591/187、单轴最大平移速度 1.5 m/s、电机轴最高目标 6000 RPM。遥控输入参数放在 `remote_control.h`：`DT7_STICK_MAX` 与 `AT9S_STICK_MAX` 分别定义两种协议的幅度，当前均为 660；`REMOTE_STICK_DEADBAND` 为 10。`remote_get_stick_normalized()` 在遥控模块完成死区、归一化和限幅，底盘直接读取比例。轮径和速度为初始示例，必须按实车核对；PID 沿用原示例参数，仍需实车调试。斜向同时满杆时合速度可高于单轴速度，最终受轮速上限约束。

前方为 +X、左方为 +Y，俯视逆时针旋转为正。令 x=vx/√2、y=vy/√2、r=wz×中心到轮心距离，当前四轮速度分配为 `[-x-y+r, -x+y+r, x+y+r, x-y+r]`。2026-11-02 用户确认原横移方向整体相反，按本车观察翻转横移投影系数；该调整仍需下载后确认，几何布局与旋转方向未据此完成验收。按轮半径与减速比转换成电机轴 RPM，应用安装方向后统一等比例限幅，再交给四个独立 PID。反馈使用原始电机 RPM，不再次反向。混合运动超限时平移和旋转一起等比例缩小。

`chassis.target` 可查看 vx/vy（m/s）和四路目标 RPM。`chassis.measure.motor_rpm` 是反馈转速，`chassis.output.wheel_current_raw` 是 CAN 电流指令。VOFA 三通道为左后轮的目标 RPM、反馈 RPM、电流指令。

拨杆按上表控制底盘失能，正常模式和小陀螺均检查 IMU 就绪状态，正常模式另外使用航向闭环；遥控离线或电机离线仍不自动清零，遥控离线保留最后有效输入和拨杆模式。机械偏差与打滑仍需实车调试。

本轮测试覆盖 DT7/AT9S 全部拨杆组合、非法位置、左右旋转轮速、小陀螺带平移及比例限速、失能清零与重新使能积分清除。以下 2026-10-30 记录为仅平移的历史版本；当前修改尚未上板验证。

2026-11-02 验证：`build/chassis_modes_20261102/host` 正式主机测试 52/52 通过；GCC ARM Debug 完整构建通过，产物 `build/chassis_modes_20261102/firmware/dm_mc02.elf`；Keil AC6 6.22 构建 0 errors / 0 warnings，产物仍为 `build/keil/mc02_h723_framework.axf`。未烧录，首次需架空确认轮序、转向和拨杆失能。

## 修改与验证

以下为早期底盘接入的验证记录，当时仅修改 `User/App/Task/control_task.c/.h`；当前模块位置和工程同步情况见上方“底盘模块拆分”。

正式 `tests/test_control.c` 已同步四轮全向接口，并合入 `tmp/chassis_20261030/` 的底盘专项断言，覆盖轮速方向与换算、等比例限速、四路反馈闭环、零输入、死区和左右摇杆映射；同时保留遥控超时、无效帧、时间回绕及 PID 异常值测试。正式入口在 DT7/AT9S 两种协议下编译真实控制、遥控、PID 与滤波代码。下方专项入口保留供独立复现，不代替整车验收。

```text
cmake -S tmp/chassis_20261030 -B tmp/chassis_20261030/build -G Ninja -DCMAKE_C_COMPILER=C:/msys64/ucrt64/bin/gcc.exe
cmake --build tmp/chassis_20261030/build
ctest --test-dir tmp/chassis_20261030/build --output-on-failure
```

2026-10-30：DT7/AT9S 两个专项目标均通过；ARM GCC Debug 完整固件构建通过，产物为 `tmp/chassis_20261030/firmware/dm_mc02.elf`。测试覆盖前后左右轮速符号与换算、斜移、超速限幅、四路反馈闭环、零输入、死区、输入限幅、DT7/AT9S 左摇杆映射及右杆不参与控制。尚未烧录或验证实车运动。

## 2026-11-16：云台 DR16 输入与朝向换算

默认底盘输入已改为云台板 CAN1 `0x310`，不再依赖下板 UART5 遥控。正常模式和小陀螺平移按 Yaw 相对角度跟随云台朝向，方向/零位尚未实测时保持失能。上板 CubeMX 串口配置按用户要求后续处理。详见 [板间协议与调试步骤](gimbal_chassis_link.md)。
