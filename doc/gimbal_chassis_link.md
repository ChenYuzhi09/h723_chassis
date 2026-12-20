# 遥控转发与底盘联调

四轮悬空，DR16 接 F407，两板 CAN1 接通。先把两个拨杆都拨下，再按顺序检查。

1. **上板收到遥控了吗？** F407 的 `remote_ctrl.frame_sequence` 应持续变化。如果它不动，先查 DBUS 接线和 `dr16_uart_config_valid`。
2. **下板收到遥控了吗？** H723 的 `detect_info.status.remote_online` 应为真。如果为假，先看 F407 的 `control_info.remote.snapshot.frame_sequence` 是否变化，再查 CAN1。
3. **底盘动作对吗？** 切到左中右上或左中右中。在 [确认方向和机械零位](#实车联调顺序) 后，左杆前推查平移，右杆横推查车头对准，松杆并对准后查停车保持。三个动作均待实车验证。 [各动作应看到什么](#底盘运动)

需要进一步定位时，查 [底盘 Watch](#底盘与-imu-温控-watch)、[CAN 报文字节](#板间协议)或 [Yaw 调参](#只连接下板调-yaw)。

## 遥控数据链路

**DR16 → F407（USART3）→ 滑环（CAN1 `0x310`）→ H723 → 四轮（CAN3 `0x200`）**

- **F407 每 5 ms 转发遥控。** 收到新样本或切换到有效来源时，板间样本序号递增。重复发送沿用原序号。 [DR16 解码](../../f407_gimbal/User/Device/remote_control.c) · [板间发送](../../f407_gimbal/User/App/Task/can_task.c) · [图传接管](../../doc/remote_control_guide.md)
- **H723 每 1 ms 计算并发送输出。** 收到新的 `0x310` 样本时更新 `chassis_remote_ctrl.last_update_ms`，50 ms 无新样本判为离线。控制任务用同一份遥控快照计算四轮和 Yaw 输出。 [板间接收](../User/App/Task/can_task.c) · [控制任务](../User/App/Task/control_task.c)

F407 的 [bsp_uart.c](../../f407_gimbal/User/Bsp/bsp_uart.c) 使用 36 字节循环 DMA 和 HAL ReceiveToIdle，处理跨缓冲帧、重复回调位置和空闲后的短帧，串口出错后重启接收。H723 从 CAN1 识别标准 ID、经典 CAN、8 字节的板间数据帧，CAN2 和 CAN3 分别用于 Yaw 电机和四轮等外设。

## 底盘运动

| 在跟随档怎么操作 | 应看到什么 |
| --- | --- |
| 左杆向前推 | 平移方向指向云台正前方 |
| 左杆回中，右杆横推 | 云台转动，车头原地朝云台方向转 |
| 两杆回中，车头与云台角差在 ±2° 内 | 四轮先制动，四轮在线且停稳后进入轮位保持 |

小陀螺档也按云台朝向平移，车身以固定角速度旋转。原地档四轮电流为零，双下整车失能。 [完整拨杆表](../../doc/remote_control_guide.md)

## 右杆控制云台

跟随档和小陀螺档下，右杆横向改变云台 IMU 坐标中的 Yaw 目标角，回中后 F407 保持最后的目标角。右拨杆在上端且折叠机构已展开停稳时，右杆纵向可调 Pitch。

F407 每 1 ms 经 CAN1 发送标准 8 字节帧 `0x311`，不再计算 Yaw 力矩。`0x310` 遥控报文仍每 5 ms 发送。

| 字节 | 内容（有符号数均为 int16，高字节在前） |
| --- | --- |
| 0–1 | Yaw 目标角，0.01°，范围 −180°～+180° |
| 2–3 | 云台 IMU Yaw 实际角，0.01° |
| 4–5 | 云台 IMU Yaw 角速度，0.001 rad/s |
| 6 | bit0 请求 Yaw 工作，bit1 视觉模式，bit2 上板 IMU 无效或至少 50 ms 未更新，bit5 重锁保持 |
| 7 | 重锁确认序号 |

H723 的 `control_task()` 每 1 ms 调用 `yaw_control_update()` 运行角度环和角速度环，再按 `chassis_calibration.gimbal_yaw_direction` 换算安装方向，经 CAN2 发送 MIT 力矩。闭环反馈来源为 F407 云台 IMU，角度环按跨 ±180° 的最短角差计算。 [控制任务](../User/App/Task/control_task.c) · [Yaw 控制接口](../User/App/Module/yaw_control.h)

旧版 Yaw 辨识录波每两拍记录一次，最多 2500 条。记录含 MCU 时间、两路反馈到达时刻、目标角、反馈角、角速度、力矩指令、力矩反馈、杆量和状态位。力矩为电机坐标，拟合时按安装方向换算到 IMU 坐标。录波实现已移至 [试车目录](../tests/bench/)。

H723 分别检查 `0x310` 遥控和 `0x311` Yaw 数据是否超时。遥控离线、Yaw 数据过期或双下失能时，下板发送零力矩并清空 PID 积分，CAN2 继续周期发送。驱动器力矩映射使用 `TMAX=10 N·m`。

冷上电时，下板先发一次 Yaw 使能帧。若遥控及上板 Yaw 数据均有效、当前档位请求 Yaw 工作，且达妙新鲜反馈 `dm_yaw_motor.data.state` 为 `0`（未使能），下板每 100 ms 补发一次使能，期间发送零力矩。驱动回报 `1`（已使能）后停止补发，恢复正常闭环。冷启动是否曾漏收首帧及补发效果仍待实板复测。

## 只连接下板调 Yaw

上下板都更新本次固件，上板保持运行；EmberProbe 只需连接下板 DAP。手动调参直接修改下板 `yaw_control`，不再修改上板 `PID_Yaw_IMU`。

| 下板 Watch 路径 | 用途 |
| --- | --- |
| `yaw_control.manual.angle.param` | 手动角度环参数，输出为角速度 rad/s |
| `yaw_control.manual.rate.param` | 手动角速度环参数，输出为力矩 N·m |
| `yaw_control.target.angle_deg` / `yaw_control.target.rate_rad_s` | 云台 IMU 坐标下的角度环目标（deg）与角速度环目标（rad/s） |
| `yaw_control.measure.angle_deg` / `yaw_control.measure.rate_rad_s` | F407 云台 IMU 的实测航向（deg）与角速度（rad/s），经 CAN1 `0x311` 转发 |
| `yaw_control.target.error_deg` | 回绕处理后的最短航向角差，deg |
| `yaw_control.manual.angle.output` / `yaw_control.manual.rate.output` | 双环输出 |
| `yaw_control.output.torque_nm` | 安装方向换算前的最终力矩 |
| `yaw_control.status.active` / `yaw_control.status.input_online` | 闭环工作状态、Yaw 板间样本是否在超时窗口内 |
| `yaw_control.vision.angle.param` / `yaw_control.vision.rate.param` | 视觉模式使用的双环；手动模式不调这里 |
| `dm_yaw_motor.data` | 电机实际位置、速度、力矩和反馈时间 |
| `fdcan1_tx_frame.data`、`fdcan2_tx_frame.data`、`fdcan3_tx_frame.data` | 板间、Yaw 和四轮发送缓冲区的原始字节。 |
| `supercap.tx` | 超电最近成功入队的命令内容与时间。 |
| `fdcan_diagnostics[0..2]` | 各总线入队成功/失败、接收帧与总线关闭累计 |

运行参数通过各环的 `.param.kp/ki/kd/limit_integral/limit_output` 修改；重新上电会从下板 [config.c](../User/App/config.c) 的 `yaw_pid_defaults.manual` 和 `yaw_pid_defaults.vision` 重新装载。测定后把参数写回此处。角度环为 `angle`，角速度环为 `rate`。

### 底盘与 IMU 温控 Watch

| 下板 Watch 路径 | 含义 |
| --- | --- |
| `chassis.status.mode` / `control_diagnostics.chassis_output_status` | 实际底盘模式 / 四轮输出状态 |
| `chassis.measure.gimbal_yaw_rad` | Yaw 电机编码器换算的云台相对车体航向角，rad，俯视逆时针为正 |
| `chassis.measure.gimbal_yaw_valid` | 相对角反馈及零位、安装方向配置有效 |
| `chassis.measure.yaw_rate_rad_s` / `chassis.measure.imu_valid` | H723 底盘 IMU 的实测车体角速度（rad/s）与有效状态 |
| `chassis.target.vx_m_s` / `chassis.target.vy_m_s` / `chassis.target.wz_rad_s` | 车体坐标中的纵向与横向平移目标（m/s）及车体旋转目标（rad/s） |
| `chassis.parking.state` | 关闭、制动或保持轮位 |

| 环路 | Watch 参数路径 | 上电默认值 |
| --- | --- | --- |
| 四轮速度 PID | `chassis.wheel_pid[0].param` 到 `[3].param`，顺序为左后、左前、右前、右后 | `chassis_wheel_pid_defaults` |
| 车头跟随 PID | `chassis_heading_param.kp`、`.ki`、`.kd`、`.limit_integral`、`.limit_output` | `chassis_heading_defaults` |
| IMU 温控 PID | `imu_temp_pid.param` | `imu_temp_pid_defaults` |

H723 用 CAN2 电机位置扣除机械零位，再换算安装方向，得到平移和车头对准共用的 `gimbal_yaw_rad`。反馈无效时保留上一次有效值。DBUS 左杆前推为负、左推为正，下板先对纵向取反，再转换到车体坐标。 [底盘实现](../User/App/Module/chassis.c)

车头对准使用角差比例、积分和车体角速度阻尼，转速上限由 `chassis_heading_param.limit_output` 给出。积分默认关闭，启用时按 1 ms 周期累加。`chassis.heading.error_integral` 和 `chassis_heading_param.limit_integral` 的单位都是 rad·s。退出跟随档或开始驻车制动时清零。输出饱和时暂停会继续推向饱和的积分。

本轮仅迁移控制位置，保留手动初值：角度环 P=0.8、输出限幅 50 rad/s；速度环 P=1、I=0.1、积分累加值限幅 1.2、力矩限幅 3 N·m。这些是迁移前数值，尚未根据迁移后的实车响应重新整定。先观察角速度和力矩，再调速度环，随后调角度环。

## 板间协议

两板的报文 ID、字节位置与状态位集中在 [board_can_protocol.h](../../f407_gimbal/User/App/board_can_protocol.h)。[主机测试参考字节](../../f407_gimbal/tests/board_can_vectors.h)供上下板共同核对。

上下板 CAN1 均沿用 1 Mbit/s，标准 ID `0x310`，经典 CAN，8 字节，无 BRS。此报文替代上板旧模板中信息不完整的 `0x302` 发送；旧解析函数作为参考保留。

| 字节 | 内容 |
| --- | --- |
| 0–1 | 右杆横向，int16，高字节在前，去中值后约 ±660 |
| 2–3 | 左杆横向，int16，高字节在前 |
| 4–5 | 左杆纵向，int16，高字节在前 |
| 6 | bit7–5 固定 `101`，bit4 表示所选来源提供了有效样本，bit3–2 为左拨杆，bit1–0 为右拨杆 |
| 7 | F407 分配的输入样本序号，8 位自然回绕。来源切换或新样本递增，CAN 重发沿用原序号 |

拨杆编码为上 `1`、中 `3`、下 `2`。各组合对应的整车档集中在 [拨杆表](../../doc/remote_control_guide.md)。

参考字节 `FE B6 00 00 02 94 BF 01` 表示右横 -330、左横 0、左纵 +660、两拨杆中位、有效位为 1、序号为 1。持续重发该帧时，下板只接受第一个新序号，随后按 50 ms 超时处理。

## 控制来源与切换约定

F407 的 `control_info.remote.source` 显示输入来自 DR16 还是图传，`control_info.mode.vehicle` 显示选中的整车档。图传鼠标有位移时，F407 用 `CONTROL_KEYBOARD` 处理该周期的云台控制。H723 按收到的拨杆值选择底盘模式。 [拨杆与图传切换](../../doc/remote_control_guide.md)

## 实车联调顺序

1. **CubeMX 已完成。** 用户已迁移上板 `.ioc` 至 CubeMX 6.18.1 / F4 V1.28.3；USART3 已生成并同步为 100000 baud、9-bit word、even parity、1 stop。C 板专用 DBUS 经板载反相电路连接 USART3/PC11，不在软件中再次取反。实际启动后仍应观察 `dr16_uart_config_valid` 为真。
2. DR16 接上板 DBUS 接口，两板连通 CAN1。四轮悬空、拨杆双下。按 [遥控数据链路](#遥控数据链路) 依次确认串口配置有效、DR16 与板间序号递增、下板遥控在线。
3. 核对电机工具中 Yaw 的实际 CAN ID 和 MIT `P_MAX`。2026-11-18 导出的 [Yaw 参数](../../doc/yaw/4310.txt) 为控制 ID `1`、反馈 ID `17（0x11）`、PMAX `3.14159`、VMAX `30`、TMAX `10`。Yaw 接下板 CAN2，量程在 `motor.c` 中配置。
4. 从上方看，云台逆时针转动时反馈位置增大，设 `chassis_calibration.gimbal_yaw_direction=+1`；减小则设 `-1`。正常运行直接使用位置反馈进行坐标转换。
5. 当前固件的零点默认是 `-0.0316867828 rad`。如需修正，保持底盘停转，将云台正前方对准车头，把 `dm_yaw_motor.data.position` 原样填入 `chassis_calibration.gimbal_yaw_zero_rad`。调试器写入立即生效，重启后恢复默认值。
6. 架空四轮，将拨杆置于左中右上或左中右中。左杆回中，横推右杆，核对云台相对车体的角差 `chassis.measure.gimbal_yaw_rad`、车体角速度目标 `chassis.target.wz_rad_s` 和车轮转向。右杆回中后，手动将云台与车头对准至 ±2° 内，确认目标转速归零。停稳后检查 `chassis.parking.state` 是否为 `CHASSIS_PARK_HOLDING`，轻拨单轮，确认该轮目标转速指向原轮位。
7. 对准后轻推左杆向前，核对四轮 `0x201` 左后、`0x202` 左前、`0x203` 右前、`0x204` 右后的方向。若仅平移方向仍存在固定偏差，可单独校正 `chassis_calibration.translation_offset_deg`。该偏角只影响平移输出，机械零位同时影响平移和车头跟随。

此处的机械零位是云台对准车头时的电机位置读数，保存在 H723 的 `chassis_calibration.gimbal_yaw_zero_rad`。

## 历史试车流程

### Pitch 小陀螺调试

本节记录旧版联调流程。当前 F407 固件已移除自动试车入口。

左上右下时写 F407 的 `pitch_debug_request=1`。展开到位后静止保持 3 秒，再原地小陀螺 6 秒。旋转结束后先停转并保持 Pitch 1 秒，再沿正常折叠流程收回，折叠到位后结束。Pitch 在静止和旋转阶段保持同一目标，Yaw 在旋转阶段使用常规稳向。H723 同时要求真实调试档和新鲜的上板请求，底盘平移指令为零。Pitch 试验执行时屏蔽其他 Yaw 调试请求，摩擦轮和拨弹关闭。切出调试档或写 `pitch_debug_request=2` 可立即停止。用 `pitch_debug_phase` 读回阶段（0 空闲、1 展开、2 静止、3 旋转、4 完成、5 中止、6 停转保持、7 收回）。

### Yaw 调试命令

本节记录旧版试车流程。当前 H723 正式固件已移除 Yaw 试车命令和自动录波，相关源码保存在 [试车目录](../tests/bench/)。

切到左上右下后，确认云台已停稳再发请求。H723 消费请求后清零，执行中忽略新增起步请求。两组试验均从当前 IMU 角度立即给出 **±10°** 目标，采用现有手动双环，总力矩最多 **1 N·m**；开始时要求电机相对车头零位不超过 **0.35 rad**、IMU 角速度不超过 **0.15 rad/s**，执行中电机角差达到 **0.60 rad** 即停止。

| `yaw_debug_request` | 动作 |
| --- | --- |
| `1` / `2` | 正向 / 反向基线，惯量前馈关闭 |
| `3` | 停止试验 |
| `4` / `5` | 正向 / 反向，叠加惯量前馈 |
| `6` / `7` | 正向 / 反向车头跟随联动。Yaw 目标在 250 ms 内变化 ±15°，再保持 8 s。手动限幅最高取 2 N·m。 |
| `8` / `9` | 正向 / 反向大行程联动。Yaw 目标在 750 ms 内变化 ±45°，再保持 8 s。手动限幅最高取 2 N·m。 |

联动开始前两杆须回中、底盘 IMU 有效且车头停稳。底盘使用现有车头跟随控制，平移目标为零。录波以 5 ms 间隔记录 Yaw 电机角、底盘实际与目标角速度，最多 2500 条；其他试验维持 2 ms 间隔。

惯量前馈采用本次装配的等效惯量试验值 **0.071 kg·m²**。辅助轨迹按 **1.2 rad/s、6 rad/s²** 规划，速度差分得到角加速度，仅用于计算约 **±0.426 N·m** 的惯量前馈。前馈与速度环力矩相加后再做总限幅，手动双环的角度目标仍用同一个阶跃。

旧试车入口和采样变量见 `tests/bench/`。调试开始时自动记录约 5 秒，状态位 bit3 标出调试输出区间，bit4 标出惯量前馈试验。RAM 记录现为 48 字节一条，在原 `torque_fb_nm` 和 `stick` 之间插入电机坐标下的 `torque_pid_nm`、`torque_ff_nm` 两个 float。上一段录满并读走后再开始下一次试验。惯量前馈的实车效果待对比验证。

## 历史验证记录

- 下板 57 项主机测试通过，新增 DT7/AT9S 两种构建下的板间输入、正负方向、±90°/180°、跨 ±π、旧序号、时间回绕及失联测试。
- 上板 4 项主机测试通过，新增真实 DBUS 校验、固定参考报文、时间/序号回绕，以及循环 DMA 消费位置、重复事件、半帧、跨缓冲和短帧恢复测试。
- 上下板 ARM GCC Debug、Release 均构建成功，Keil 工程清单检查通过。F407 仍有旧模板的未使用项及 DSP 静态库 wchar_t、GNU-stack/RWX 链接告警，构建成功不代表这些告警已修复。
- 日志和改前源码备份保存在工作区 `tmp/dr16_chassis_20261116/`。F407 目录未初始化 Git，本轮未新建仓库；下板改动保存为本地 Git 提交。
- 后续 C 板验证：CubeMX 同步完成，上板现有 5 项主机测试、Debug/Release 和 Keil 清单检查通过；烧录、实际接收、真实电机 ID/方向/范围确认及零位采集仍未完成。
