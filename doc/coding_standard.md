# 电控组编码与协作规范

适用项目：`h723_chassis`，达妙 DM-MC02（STM32H723VGT6）电控模板。本文按本项目的 C 代码、目录和工具配置制定，是该模板的编码与协作依据。

## 1. 适用范围

- 自主维护的固件代码放在 `User/`，主机测试放在 `tests/`，辅助脚本放在 `tools/`。
- CubeMX 生成代码、HAL、CMSIS、FreeRTOS 和其他第三方代码保留原有接口与风格，不批量改名或格式化；移植模块保留原作者和许可证声明。
- 新增代码遵守本文。历史代码中的其他命名差异不在功能修改时顺带批量纠正。
- 保留后续 C++ 支持以及暂未使用的函数和代码，不因当前未调用而删除。测试代码不要求统一排版，接口改名时同步引用即可。
- 规范与现有接口、项目配置或实际需求冲突时，先列出具体冲突、影响范围和建议，询问项目负责人后再改。已实施但尚未确认的规范调整也需确认；未回复不代表认可，不自行回退。

## 2. 命名

### 基本规则

| 对象 | 命名方式 | 示例 |
| --- | --- | --- |
| 自主维护的源码文件 | 小写，下划线分词 | `bsp_can.c`、`control_task.h` |
| 自定义函数 | 小写，下划线分词，通常带模块前缀 | `pid_init()`、`bsp_time_ms()` |
| 变量、参数、结构体成员 | 小写，下划线分词 | `limit_output`、`last_update_ms` |
| 结构体、枚举类型别名 | 大驼峰，不追加强制后缀 | `PidInfo`、`RemoteInfo`、`TrajectoryLimiter` |
| 宏、枚举常量 | 全大写，下划线分词 | `DMA_BUFFER`、`REMOTE_TIMEOUT_MS` |

不要求函数使用大驼峰，也不要求类型名追加 `_Typedef`。这些约定适用于此前已确认的 RoboCore 风格改名。

HAL、CMSIS、FreeRTOS 接口、厂商回调和第三方协议名称沿用原名。卡尔曼矩阵的 `A`、`H`、`K` 等数学名称，以及裁判系统的 `xxx_t` 类型保留。

兼容 CMSIS 矩阵接口的 `pData`、协议中的按键名及数学参数 `Q1/Q2/R` 等也保留；自定义容器成员使用 `mat/data/output` 等小写名称。

### 变量与物理量

变量名称表达意义和用途。布尔量使用 `bool`，名称可用 `is_`、`has_`、`can_` 等前缀；短循环下标可以使用 `i`、`j`。

物理量在名称或注释中说明单位。涉及姿态、坐标变换或传动时，说明坐标系、正方向以及减速器前后的量，不为增加单位后缀而自动重命名现有接口。

| 单位或含义 | 示例 |
| --- | --- |
| 弧度、角度 | `yaw_rad`、`yaw_deg` |
| 角速度 | `target_speed_rad_s`、`rotor_speed_rpm` |
| 电流、转矩 | `motor_current_a`、`torque_cmd_nm` |
| 时间 | `last_rx_time_ms`、`control_dt_s` |
| 协议原始值 | `encoder_raw` |

### 类型与宏示例

```c
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define MOTOR_FEEDBACK_TIMEOUT_MS 100U

typedef enum
{
    CONTROL_MODE_STOP,
    CONTROL_MODE_SPEED,
} ControlMode;

typedef struct
{
    float target_speed_rad_s;
    float measured_speed_rad_s;
    uint32_t last_rx_time_ms;
    bool is_online;
} MotorState;
```

示例中的超时值仅用于说明命名，具体值按设备和应用设置。整数及浮点常量使用与类型匹配的后缀，例如 `100U`、`0.0f`。

## 3. 文件与模块布局

保留当前目录名称及大小写，不强制改成大驼峰，不强制拆分 `Src/Inc`。同一模块的 `.c/.h` 放在一起。

| 目录 | 职责 |
| --- | --- |
| `User/App/` | `app.c/.h` 负责启动与任务创建，`config.h` 保存应用配置 |
| `User/App/Task/` | 任务入口、周期调度和模块调用 |
| `User/App/Module/` | 底盘、拨弹盘等功能模块；各模块 `.c/.h` 直接平铺，不再分子目录 |
| `User/Device/` | 电机、遥控器、IMU、裁判系统和上位机等设备接口 |
| `User/Algorithm/` | PID、滤波、矩阵、轨迹限制等纯计算模块 |
| `User/Bsp/` | CAN、UART、SPI、PWM、ADC、时间等板级封装及链接脚本 |
| `tests/` | 主机测试与硬件桩 |
| `tools/` | 工程同步和辅助脚本 |
| `doc/` | 项目说明、CubeMX 配置说明和已知问题 |

算法模块保持纯计算，不因接入车辆而增加 HAL 或 RTOS 依赖。模块内部使用的函数和变量优先加 `static`；跨模块使用的声明集中放在所属模块头文件中。

自己的业务文件放入 `User/`。CubeMX 管理的源码只修改 `USER CODE BEGIN/END` 区域；`CubeMX/CMakeLists.txt` 是已由项目维护的构建入口，不受此源码区域限制。

## 4. 编码、换行与排版

### 编码和换行

- 编码使用 **UTF-8 无 BOM**。
- 文本文件在工作区使用 **CRLF**，Git 仓库保存 **LF**，由 `.gitattributes` 自动转换，提交前无需手动处理。
- 二进制文件不转换换行。
- Keil 编码需单独设置：**Edit → Configuration → Editor → Encoding → Encode in UTF-8 without signature**。

### 排版规则

C 代码以模板根目录的 `.clang-format` 为准：

- 4 个空格缩进，不用 Tab 缩进。
- 花括号独占一行；条件和循环只有一条语句时也加花括号。
- 指针写为 `Type *name`，只读指针参数按接口语义使用 `const`。
- 不设列宽上限，不因行长自动拆分表达式或函数调用；保留语句、花括号等正常结构换行。
- `switch` 的 `case` 与 `switch` 对齐，分支内容缩进一级。
- 连续声明、赋值、宏和尾注释的对齐交给格式化工具。
- 保留已有 `#include` 顺序，不自动排序。
- 文件末尾保留换行，不堆叠空行。

```c
static float speed_error(const MotorState *state)
{
    if (state == NULL)
    {
        return 0.0f;
    }

    return state->target_speed_rad_s - state->measured_speed_rad_s;
}
```

`.clang-format` 管排版，`.editorconfig` 管编辑器的编码、换行和缩进默认值，`.gitattributes` 管 Git 的文本转换。修改方案时同步核对这三个配置，不在文档中复制一份完整配置再分别维护。

CLion 使用 ClangFormat 后按 **Ctrl + Alt + L**，VS Code 使用 Microsoft C/C++ 扩展后按 **Shift + Alt + F**。具体设置见 [README 使用指南](../README.md#使用指南代码格式化)。

批量排版选择自主维护的 `User/`，不选整个工程，`tests/` 不要求统一排版。自动补括号后检查差异，特别是宏和条件编译附近。

## 5. 接口与注释

函数职责明确，复杂逻辑按实际需要拆分，不设固定的函数行数上限。可能失败的操作让调用方能够识别结果；修改返回值或错误行为时同步更新调用方。

公开接口推荐在头文件声明处说明用途、参数和返回值；私有实现的注释说明原因、硬件限制或算法假设，不逐句复述代码。按实际情况补充：

- 参数单位、长度和范围；
- 缓冲区所有权和有效期；
- 是否阻塞、是否允许在中断中调用；
- 并发访问要求；
- 成功、失败时的返回值及输出参数状态。

可使用 Doxygen 的 `@brief`、`@param`、`@retval` 和 `@note`，不为统一模板重写所有历史注释。修改行为时更新相关说明，不删除原作者及版权信息。

## 6. 数据与嵌入式约束

- 浮点控制量通常使用 `float`，常量带 `f` 后缀，数学函数优先使用 `sinf`、`sqrtf` 等单精度版本。
- 按接口实际情况检查长度、整数溢出、有符号与无符号运算、移位位宽、时间戳回绕和浮点非有限值。浮点转整数前确认数值及范围。
- 交给 DMA 收发的数组使用 `DMA_BUFFER`，并在声明旁注明外设。该段上电不清零，按需要初始化；定义与限制见 `User/Bsp/bsp_mcu.h`。
- GCC 链接脚本为 `User/Bsp/dm_mc02.ld`，Keil 链接脚本为 `User/Bsp/dm_mc02.sct`。修改内存布局时核对两者，CubeMX 生成脚本的变化人工合并。
- 中断中使用允许在 ISR 中调用的 FreeRTOS `xxxFromISR` 接口。调用这些接口的中断优先级按当前配置使用数值不小于 5 的可用级别，不在中断中阻塞等待。
- 本模板仅在初始化阶段使用 `malloc`，不在循环中申请，不调用 `free`；需要改变内存管理方式时先确认设计。
- `delay_us()` 使用 DWT 忙等，用于初始化等确需短等待的位置；任务中的毫秒等待使用 `vTaskDelay()`。

功能行为的调整与纯排版分别处理，不为满足风格要求改变协议、控制逻辑或运行时约定。

## 7. 工程同步、验证与协作

仅修改已有源码内容或排版，无需同步 Keil。增删源码、修改 CMake 宏或头文件路径、CubeMX 重新生成后，关闭 Keil，运行 `tools/sync_keil.bat`，看到成功提示后重新打开工程。

功能修改运行与改动相关的主机测试和固件构建；主机测试使用桌面 GCC，固件使用 ARM 工具链。纯文档修改检查内容和链接；纯排版检查差异及必要的构建，不为排版新增测试。

一次提交围绕明确目的，功能修改、格式化、改名、搬迁和调参尽量分开。说明具体改动、验证结果和未验证部分，不强制引入本项目未采用的分支或版本管理流程。

构建、Keil 同步、CLion 配置和格式化步骤维护在 [项目 README](../README.md)。尚未上板验证的内容及已知限制记录在 [KNOWN_ISSUES.md](KNOWN_ISSUES.md)。构建通过与硬件验证分别记录。
