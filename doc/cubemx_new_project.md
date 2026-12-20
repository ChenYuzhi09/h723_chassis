# 新建 CubeMX 工程

板子：达妙 DM-MC02（STM32H723VGT6）。CubeMX 6.18。
工程建在 `h723_chassis/CubeMX/`，CubeMX 生成的东西全在这个目录里；自己的代码在外层 `User/`，Keil 工程在外层 `MDK-ARM/`（由脚本生成，左侧分为 App、Task、Module、Device、Bsp、Algorithm、CubeMX、Drivers、Middlewares 共 9 个 Group）。
参数照原 h7 工程的 `.ioc`（`reference templete/h7`），标 **新** 的是有意改掉的。

## 1. 芯片

**STM32H723VGTx**（LQFP100）：Cortex-M7，最高 550 MHz，1 MB Flash，564 KB RAM，双精度 FPU。

## 2. 时钟

先在 System Core → RCC 把 HSE 设成 **Crystal/Ceramic Resonator**，再到 Clock Configuration 页填。

思路：CPU 用 PLL1；外设用 PLL2、PLL3 单独供时钟（"内核时钟"），这样改 CPU 主频不会影响 CAN、串口的波特率。

| 设置 | 说明 |
| --- | --- |
| HSE 24 MHz，PLL 源 = HSE | 外部晶振比内部 RC 准，CAN、USB、串口都需要准确的时钟 |
| PLL1：M=3、N=65、P=1、Q=4 | 24÷3×65 = **520 MHz** 作 CPU 主频。CubeMX 自动配 VOS0 电压、Flash 等待 3 |
| AHB /2 | HCLK **260 MHz**（总线和内存，上限 275） |
| APB1~4 都 /2 | **130 MHz**（外设寄存器，上限 137.5）；定时器时钟翻倍为 260 MHz |
| PLL2：M=3、N=25、P=2、Q=2 | Q 输出 **100 MHz** → FDCAN、USART1/6/9/10 |
| PLL3：M=3、N=30、P=3、Q=3、R=3 | P、Q 输出 **80 MHz** → SPI1/2/3（P）、USART2/3/4/5/7/8（Q） |
| ADC 时钟源 CLKP | 默认就是内部 HSI 64 MHz |
| USB 时钟源 HSI48 | USB 必须 48 MHz，用内部 48 MHz 振荡器，不占 PLL |

## 3. System Core

### SYS

| 设置 | 说明 |
| --- | --- |
| Debug = **Serial Wire** | 保留 PA13/PA14 作 SWD。不设的话烧一次程序后调试器就连不上 |
| Timebase = **TIM6**（**新**，原 TIM2） | HAL 的毫秒计时（`HAL_Delay`、超时）。SysTick 要给 FreeRTOS，所以 HAL 另用一个定时器。TIM6 不接引脚，只能计时；TIM2 是 32 位通用定时器，留着做 PWM、编码器 |

### CORTEX_M7

| 设置 | 说明 |
| --- | --- |
| ICache、DCache = Enabled | 指令、数据缓存，CPU 才能跑满速 |
| MPU Control = Background Region Privileged + MPU Disabled during HardFault/NMI | 只改写下面这一块内存的属性，其余地址按芯片默认规则 |
| Region 0：Enable，Base **0x24000000**，**512KB**，TEX **level 1**，全访问，允许执行，Shareable/Cacheable/Bufferable 全 **Disable** | 把 AXI SRAM 设成不经过缓存。**原因**：DMA 直接读写 RAM，不经过 DCache，CPU 可能读到缓存里的旧数据。DMA 缓冲区放这里（代码里加 `DMA_BUFFER`，链接脚本 `User/Bsp/dm_mc02.ld` 的 `.dma_buf` 段）就不用手动刷缓存 |

### DMA

DMA 让外设和内存自己搬数据，不占 CPU。**Circular** 搬完自动从头再来，适合持续接收；**Normal** 搬一次就停，适合发送。FIFO 全关。

| 请求 | Stream | 模式 | 优先级 | 用途 |
| --- | --- | --- | --- | --- |
| UART5_RX | DMA2 S3 | Circular | Very High | 遥控器 DR16 |
| SPI2_RX / TX | DMA1 S1 / S2 | Normal | Very High / Medium | IMU BMI088 |
| USART1_RX / TX | DMA1 S5 / S6 | Normal | Very High | 裁判系统（BSP 启动时将接收改为 Circular） |
| USART2_RX / TX | DMA1 S7 / DMA2 S0 | Circular / Normal | Medium | 485 口 |
| USART3_RX / TX | DMA2 S1 / S2 | Circular / Normal | Medium | 485 口 |
| UART7_RX / TX | DMA1 S3 / S4 | Circular / Normal | Low | UART7 口 |
| USART10_RX / TX | DMA2 S4 / S5 | Circular / Normal | Very High | UART10 口 |
| ADC1 | DMA2 S6 | Circular | Low | 电池电压连续采样 |

**新**：不加 MEMTOMEM（原来占 DMA1 S0，没用到）。

### NVIC

| 设置 | 说明 |
| --- | --- |
| 分组 4 bits 抢占 | 16 级抢占优先级，0 最高。FreeRTOS 要求 |
| 所有外设中断抢占优先级 **5** | 中断里要调 `xxxFromISR` 的，优先级数值必须 ≥ 5（`configMAX_SYSCALL_INTERRUPT_PRIORITY`），否则会破坏 FreeRTOS 内部数据 |
| Code generation 页：外设中断都勾 **Call HAL handler** | 中断函数里才会调 `HAL_xxx_IRQHandler`，HAL 才会回调我们的接收函数。漏勾 = 中断函数是空的，能编译但收不到数据 |

## 4. 引脚

| 引脚 | 功能 | 设置 | 用途 |
| --- | --- | --- | --- |
| PH0、PH1 | RCC_OSC_IN/OUT | | 24 MHz 晶振 |
| PA13、PA14 | SWDIO/SWCLK | | 调试口 |
| PA11、PA12 | USB_OTG_HS DM/DP | Device_Only_FS | Type-C，虚拟串口连视觉上位机 |
| PA9、PA10 | USART1 TX/RX | | 裁判系统 |
| PD5、PD6、PD4 | USART2 TX/RX/DE | RS485 硬件流控 | 485 口。DE 控制收发方向，硬件自动切 |
| PD8、PD9、PB14 | USART3 TX/RX/DE | RS485 硬件流控 | 485 口 |
| PC12、PD2 | UART5 TX/RX | PD2 Very High | DBUS 遥控器 |
| PE8、PE7 | UART7 TX/RX | | UART7 口 |
| PE3、PE2 | USART10 TX/RX | | UART10 口 |
| PD1、PD0 | FDCAN1 TX/RX | | CAN1 |
| PB6、PB5 | FDCAN2 TX/RX | | CAN2 |
| PD13、PD12 | FDCAN3 TX/RX | | CAN3（经典 CAN，底盘四轮） |
| PB13、PC1、PC2_C | SPI2 SCK/MOSI/MISO | Very High | BMI088 |
| PC0 | Output | **ACCEL_CS**，初始高，Medium | BMI088 加速度计片选（低有效，所以默认高） |
| PC3_C | Output | **GYRO_CS**，初始高，Medium | BMI088 陀螺仪片选 |
| PE10 | EXTI10 | **ACCEL_INT**，上升沿 | 加速度计数据就绪。中断没开，代码定时读 |
| PE12 | EXTI12 | **GYRO_INT**，上升沿 | 陀螺仪数据就绪，同上 |
| PB1 | TIM3_CH4 | PWM | IMU 加热电阻，恒温让零偏稳定 |
| PC4 | ADC1_INP4 | 单端 | 电池电压（11:1 分压） |
| PC14 | Output | **POWER_OUT1_EN** | 上方 XT30 的 24V 输出开关 |
| PC13 | Output | **POWER_OUT2_EN**，初始低 | 下方 XT30 的 24V 输出开关 |
| PC15 | Output | **POWER_5V**，初始高 | 排针 5V 供电开关 |

没写的上下拉都是 No pull。

## 5. 外设参数

### FDCAN

**位时间怎么算**：100 MHz ÷ Prescaler 5 = 20 MHz，即每个时间份额 50 ns；一位 = 1 + Seg1 14 + Seg2 5 = 20 份 → **1 Mbit/s**，采样点在 15/20 = 75%。SJW 5 允许重同步时调整的份额数，容忍两端时钟偏差。

**Message RAM**：三路 FDCAN 共用一块 10 KB 的报文 RAM，Offset 给每路划自己的区域，不能重叠。

| 外设 | 设置 | 说明 |
| --- | --- | --- |
| FDCAN1 | **Classic**；Nominal：Prescaler 5、SJW 5、Seg1 14、Seg2 5；Data 段同 Nominal；Auto Retransmission **Disable**；Std Filters 1；Rx FIFO0 8 个、8 字节；Tx FIFO 8 个、8 字节 | DJI 电机。关自动重传：发不出去就丢，下个周期发新值，避免旧指令堵总线 |
| FDCAN2 | Classic；位时间同上；Offset **853**；Std Filters 1；Rx FIFO0 **0**、Rx FIFO1 **8**；Tx FIFO 8 | 收到的帧走 FIFO1（代码里 CAN2 开的是 FIFO1 中断） |
| FDCAN3 | **Classic**；Nominal 同上；Offset **1706**；Std Filters 1；Rx FIFO0 8 个、**64** 字节；Tx FIFO 8 个、**64** 字节 | 本车底盘四个 C620，1 Mbit/s，控制帧 `0x200`、反馈 `0x201～0x204`，每帧 8 字节，不使用 BRS。缓冲容量及原 Data 段参数保留，经典模式不使用 FD 数据段速率 |

### 其他

| 外设 | 设置 | 说明 |
| --- | --- | --- |
| SPI2 | 全双工主机；8 bit；CPOL High、CPHA 2 Edge（模式 3）；Prescaler 8；NSS 软件 | 80÷8 = 10 Mbit/s，BMI088 允许的上限。两颗传感器共用总线，片选用 PC0/PC3 手动控制 |
| TIM3 | CH4 PWM；Prescaler 130-1；Period 20000-1；Auto-reload preload Enable | 260 MHz÷130 = 2 MHz 计数，20000 个一周期 → 100 Hz。比较值 0~19999 对应加热功率 0~100% |
| UART5 | CubeMX 默认 100000；9 bit（含校验）；Even；2 停止位 | 运行时默认 DT7 DBUS；BSP 按 config.h 覆盖串口格式：DT7 8E1，AT9S 8E2，波特率均 100000 |
| USART1 | 115200，8N1 | 裁判系统协议规定 |
| USART2、USART3 | 921600；Oversampling 8；Asynchronous + RS485 | 高波特率下 8 倍过采样分频误差更小 |
| UART7、USART10 | 921600，8N1 | 通用口（图传、调试） |
| ADC1 | Async /64；Continuous；DMA Circular；2 个转换，都是 Channel 4，Rank1 采样 32.5 周期、Rank2 1.5 周期 | 电池电压。代码只读 Rank1，Rank2 可以去掉（转换数改 1） |
| ADC3 | Sync PCLK/4；Discontinuous；Temperature Sensor、Vbat、Vrefint；Rank1 = 温度传感器 | 芯片内部量。**代码没用到，可以不开** |
| USB_OTG_HS | Device_Only_FS | 芯片没接外部高速 PHY，只能全速 12 Mbit/s |
| USB_DEVICE | Class = CDC（Virtual Port Com） | 电脑上识别为串口 |

## 6. FREERTOS

| 设置 | 说明 |
| --- | --- |
| Interface = **CMSIS_V2** | 让 CubeMX 生成内核和 GCC 移植层。业务代码直接用原生 API（`xTaskCreate`） |
| 删掉 `defaultTask`，只建 `startup`：Priority **osPriorityRealtime7**，Stack **512** 字，Entry `startup_task`，Code Generation **Default**，Allocation **Dynamic** | 启动任务：CubeMX 在它开头放 USB 初始化，我们在 USER CODE 区调 `app_start()` 建其余任务，然后删掉自己。优先级最高，保证初始化完才轮到别的任务。选 As weak 会把 USB 初始化弄丢 |
| `configTOTAL_HEAP_SIZE` = **32768** | FreeRTOS 堆，任务栈和控制块从这里分配 |
| `configCHECK_FOR_STACK_OVERFLOW` = **2** | 切换任务时检查栈溢出——RTOS 里莫名死机最常见的原因 |
| `configMAX_TASK_NAME_LEN` = **32** | 调试器里能看到完整任务名 |
| `configUSE_TRACE_FACILITY` = **Enabled** | 调试器能列出所有任务的状态 |
| Include `xTaskDelayUntil` = **Enabled** | 固定周期运行（1 kHz 控制环），不随任务耗时漂移 |
| Include `uxTaskGetStackHighWaterMark` = **Enabled** | 查任务栈最少剩多少，用来调栈大小 |

**新**：Software Packs 里**不勾** X-CUBE-ALGOBUILD 的 DSP（只给头文件不给库），矩阵运算用 `User/Algorithm/matrix.c`。

## 7. Project Manager

| 设置 | 说明 |
| --- | --- |
| Project Name **dm_mc02**，`.ioc` 放在 `h723_chassis/CubeMX/` | 代码生成在 `.ioc` 所在的文件夹（`CubeMX/`），文件夹名不必和 Project Name 相同。和 `User/` 分开，重新生成时删文件碰不到 `User/` |
| Toolchain = **CMake** | 生成 CMake 文件、GCC 启动文件和链接脚本，FreeRTOS 用 GCC 移植层（AC6 也能编）。Keil 工程由脚本从 CMake 文件列表同步 |
| Heap **0x2000**，Stack **0x4000** | C 库堆 8 KB（卡尔曼初始化 `malloc` 用）；主栈 16 KB（`main` 和中断用）。任务栈不在这里 |
| Copy only the necessary library files | 只复制用到的 HAL 文件 |
| Generate peripheral initialization as a pair of '.c/.h' files | 每个外设一个 `xxx.c/.h`，`#include "fdcan.h"` 就能用句柄 |
| Keep User Code when re-generating | 重新生成时保留 `USER CODE BEGIN/END` 之间的代码 |
| Delete previously generated files when not re-generated | 关掉的外设文件会被删。所以自己的文件一律放 `User/` |

### 堆、栈和 malloc

C 的变量放在三个地方：

| 区域 | 怎么得到 | 生命周期 | 例子 |
| --- | --- | --- | --- |
| 全局/静态区 | 函数外定义，或加 `static` | 整个程序运行期间，大小编译时定 | `static float buf[10];` |
| 栈 | 函数里的局部变量 | 进函数分配，出函数自动收回 | `float buf[10];` |
| 堆 | `malloc(字节数)` 申请，`free` 释放 | 直到 `free` | `float *p = malloc(n * sizeof(float));` |

`malloc` 的用处是**大小运行时才知道**。卡尔曼滤波（`kalman_filter.c`）的矩阵尺寸由状态数决定，所以初始化时用 `malloc` 申请。
`malloc` 内存不够时返回 `NULL`；代码不检查就往里写会进 HardFault——这就是 Heap 不能用默认 0x200 的原因。

工程里有两个堆，别混：

| | C 库的堆 | FreeRTOS 的堆 |
| --- | --- | --- |
| 函数 | `malloc` / `free` | `pvPortMalloc` / `vPortFree` |
| 大小 | 本页 Heap Size（8 KB） | `configTOTAL_HEAP_SIZE`（32 KB） |
| 谁用 | 卡尔曼初始化 | `xTaskCreate` 分配任务栈和控制块 |

本页的 Stack Size 是 `main()` 和中断用的主栈，和 `malloc` 无关；任务各自的栈在 FreeRTOS 堆里。

**嵌入式里的规矩：只在初始化时 `malloc`，之后不 `free`，也不在循环里申请。** 原因：
1. 会失败：堆用完返回 `NULL`。
2. 耗时不固定：要在堆里找空位，不适合放进 1 kHz 控制环。
3. 会碎片化：反复申请释放后，总空间够却拿不出一整块。

## 8. 生成后核对

以下路径都相对 `CubeMX/`：

- `Middlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F` 存在，没有 `RVDS`。
- `Core/Src/freertos.c` 只有一处 `osThreadNew`，`startup_task` 开头是 `MX_USB_DEVICE_Init()`。
- `stm32h7xx_hal_timebase_tim.c` 用 TIM6；`stm32h7xx_it.c` 的 `TIM6_DAC_IRQHandler` 调了 `HAL_TIM_IRQHandler(&htim6)`。
- 中断函数个数 = HAL 调用个数：

  ```bash
  grep -cE '^void [A-Za-z0-9_]+_IRQHandler\(void\)' Core/Src/stm32h7xx_it.c
  grep -cE '^\s*HAL_[A-Za-z_]+_IRQHandler\s*\(' Core/Src/stm32h7xx_it.c
  ```
- 有 `CMakeLists.txt`、`CMakePresets.json`、`cmake/stm32cubemx/`、`startup_stm32h723xx.s`、`STM32H723xG_flash.ld`。
- `git diff -- CubeMX/`：`.ioc` 里只应出现这次有意改的参数；生成代码的变化应该都能对应上这些参数。
