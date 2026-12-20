# 当前模板的复用限制

范围：`User/` 自主维护代码。这里的复用主要指在同一主控上更换设备、端口、数量或业务用途。BSP 绑定 STM32H723 的 Flash 结构、GPIO 和定时器属于板级职责，换 MCU 时仍需要适配。

## 本轮已处理

- Flash 底层改为 [bsp_flash.c](../User/Bsp/bsp_flash.c) / [bsp_flash.h](../User/Bsp/bsp_flash.h)，公开按地址/长度读取、按扇区擦除、按 Flash word 编程的接口。
- IMU 槽地址、记录格式、CRC、双槽恢复和最后写提交标记均由 [imu_calibration_store.c](../User/Device/imu_calibration_store.c) 管理。保存格式和位置保持兼容。
- 新增模块职责、调用上下文、单位和移植边界说明；未重写原作者信息和既有说明。下面列出的是待改进点，本轮只补注释。

## 优先检查的地方

| 优先级 | 位置 | 当前限制 | 建议方向 |
| --- | --- | --- | --- |
| 高 | [bsp_can.c](../User/Bsp/bsp_can.c) 的 `fdcan1_rx_fifo0_rx_handler()` / `fdcan2_rx_fifo1_rx_handler()`；[motor.c](../User/Device/motor.c) 的全局实例 | BSP 直接包含电机驱动，固定把 CAN1 交给四个底盘电机、CAN2 交给四个达妙电机；实例和 ID 又放在设备协议文件里 | 将车辆电机实例和总线路由放到应用配置，BSP 只收发帧，通过回调或路由表分发。现有电机函数已接收实例，优先复用这一点 |
| 高 | [bsp_uart.c](../User/Bsp/bsp_uart.c) 的 `uart_rx_start()` / `HAL_UARTEx_RxEventCallback()` | USART1、UART5、UART7 分别固定绑定裁判、遥控、VOFA，DMA 消费和协议分发放在一起 | 保留通用的循环 DMA 增量消费，把“哪个端口接哪个协议”交给配置或回调；继续明确中断内调用约束 |
| 高 | [bsp_spi.c](../User/Bsp/bsp_spi.c) 的 `transfer_ok` / `bmi088_read_write_byte()` | 固定 SPI2，单一错误锁存状态；函数名和接口也绑定 BMI088，直接接入第二个 SPI 设备会共享状态 | 后续引入 SPI 总线/设备上下文，传入句柄并管理完整事务互斥；BMI088 保留为该接口的一个使用方 |
| 中 | [bsp_mcu.c](../User/Bsp/bsp_mcu.c) 的 `mcu_init()` | 板级初始化直接调用 `bmi088_init()`，更换传感器也要改 BSP | 将设备初始化清单放到 App；BSP 保留板级外设初始化 |
| 中 | [ins_task.c](../User/App/Task/ins_task.c) 的 `INS_TEMP_TARGET_C`；[imu_calibration_store.c](../User/Device/imu_calibration_store.c) 的温度检查 | 目标温度在 INS 中定义为 40℃，保存模块又独立写死 40℃；只改温控目标可能导致标定后保存失败 | 使用同一个明确的 IMU 温度配置；改变标定条件时同时处理旧记录的兼容性版本 |
| 中 | [quaternion.c](../User/Algorithm/quaternion.c) 的 `config.h` / `GRAVITY_ACCEL` | 算法接口虽然使用实例，观测门限仍依赖本项目全局重力配置 | 将重力值和观测门限作为实例初始化参数，减少算法对项目配置的依赖 |
| 中 | [referee_system.c](../User/Device/referee_system.c) 的 `referee_stream` / `referee_system_info`；[minipc.c](../User/Device/minipc.c) 的静态队列 | 裁判解析器和上位机收发各只有一套全局状态，裁判文件还持有 DMA 缓冲，上位机发送直接依赖 USB CDC | 将协议/队列状态放入上下文对象，DMA 缓冲和传输后端由外层绑定；需要多路时再实施 |
| 低 | [control_task.c](../User/App/Task/control_task.c)、[can_task.c](../User/App/Task/can_task.c) | 示例固定一路 M3508 速度环、四个发送槽，以及循环内 VOFA 输出 | 这是当前车辆示例的应用逻辑，可先保留。做第二种车辆时，将电机数量、映射和调试输出开关集中到车辆配置 |

建议先处理 CAN 的实例/路由配置，其次 UART 端口分发，再处理 SPI 事务上下文。这三处最容易在增加设备时反复修改底层文件。

## 已经有较好复用基础的地方

- [pid.c](../User/Algorithm/pid.c)、[lpf.c](../User/Algorithm/lpf.c) 和 [trajectory_limiter.c](../User/Algorithm/trajectory_limiter.c) 的主要计算接口使用实例，适合多个对象独立运行。
- 电机换算接口已有实例参数和达妙量程结构体，不必为了移动车辆配置而重写协议算法。
- [bsp_pwm.c](../User/Bsp/bsp_pwm.c) 的 `user_tim_set_compare()` 已接受定时器句柄和通道；`heat_power_control()` 是当前板的加热映射，保留这种映射本身合理。

## Flash 复用时要明确的边界

目前可写区仍是 `0x080C0000..0x080FFFFF`，IMU 的双槽各占一个完整擦除扇区。通用接口不会自动划分新用途，也不能让两个模块各自擦除同一扇区。新增持久参数前应先确定分区或统一记录管理，必要时一起调整 GCC / Keil 链接布局。

`bsp_flash` 的互斥只覆盖单次调用，忙时返回失败；“擦除 → 数据 → 提交标记”这类跨调用事务由业务层负责。驱动检查范围、长度、对齐、ECC 和调用上下文，业务层仍需设计版本、有效性和掉电恢复。
