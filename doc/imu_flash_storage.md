# IMU 零偏持久保存

改前基线：`2e988ba`。本轮目标：调试模式人工请求热态标定，成功后自动保存；两种模式启动均读取保存值，比赛模式拒绝标定。没有有效记录时保持姿态未就绪，不回退到历史预填值、不自动标定。

设计：预留最后两个 128 KiB 扇区（6、7，0x080C0000 / 0x080E0000），GCC 与 Keil 应用 Flash 上限同时缩至 768 KiB。两个槽交替写入，校验通过后提交；保存失败保留旧零偏。记录含版本、传感器配置标识、本 MCU UID、序号、三轴 rad/s 零偏、标定温度及 CRC32；提交标记单独占一个 32 字节 Flash word，最后写入。

读取前使用 Flash 控制器 CRC 扫描记录区并检查 ECC 错误，避免直接读取掉电损坏的 Flash word 触发 CPU 总线故障。软件 CRC、UID 和格式检查决定记录是否可用。单 Bank 写擦会暂停从 Flash 执行，保存前关闭加热，结束后重置 INS 积分时基；只在人工停机标定流程中写入，不在控制运行中自动更新。实际掉电容错仍需硬件故障注入验证。

依据：[STM32H723 RM0468](https://www.st.com/resource/en/reference_manual/rm0468-stm32h723733-stm32h725735-and-stm32h730-value-line-advanced-armbased-32bit-mcus-stmicroelectronics.pdf)、[ST AN5342 ECC 测试说明](https://www.st.com/content/st_com/en/technical-documents/an5342--how-to-use-error-correction-code-ecc-management-for-internal-memories-protection-on-stm32-mcus-stmicroelectronics_asset/chunk-003-topic-an5342-test-ecc-flash.html)，并核对仓库随附 STM32H7 HAL 的 256-bit 编程和 Flash CRC 实现。

普通下载须仅擦除应用所用扇区；整片擦除或手动擦除参数区会清除保存值，下一次启动应明确显示未标定。保存不等于本板长期漂移和比赛工况已验收。

## 当前接口

通用硬件层为 [bsp_flash.c](../User/Bsp/bsp_flash.c) / [bsp_flash.h](../User/Bsp/bsp_flash.h)：`bsp_flash_read(address, data, length)`、`bsp_flash_erase_sector(address)`、`bsp_flash_program(address, data, length)`。IMU 层负责槽地址和提交顺序，Flash 底层不再接收槽号或认识 IMU 记录。下方实板记录对应拆分前版本；本轮接口通用化保留相同地址与记录格式，通过主机回归和构建验证，尚未重新上板。

通用化后四项主机回归通过，并用改前实板参数区快照验证新保存层可直接加载原始记录。额外覆盖任意字节读取、跨缓存行和 Flash 尾部读取、写对齐与长度溢出、应用区写保护、忙时重入/ISR/关中断拒绝及失败释放占用。GCC 两种模式与 Keil AC6 构建通过；Keil 源文件列表已同步新文件名。其他模块的复用限制见 [复用性检查](reusability_review.md)。

- 调试模式 `IMU_CALIBRATION_ENABLE=1U`：启动加载已保存值；人工请求后热态标定，保存并回读验证成功才应用新零偏。不会上电自动标定。
- 比赛模式 `0U`：只加载保存值，拒绝请求。无有效记录为 `INS_CALIBRATION_REQUIRED=6`，姿态未就绪；不使用历史三个固定宏。
- `ins_calibration_info.saved` 表示当前应用零偏已保存或从有效记录加载，不表示精度已验收。`state=4` 仅在本次标定、保存和应用都成功后出现；`state=7` 为保存失败，旧 RAM 偏置保留。
- Ozone 显式入口 `Script.Exec("ImuCalibrate");`，只写请求标志。业务仍可调用 `ins_request_calibration()`，只返回是否排队成功，禁止 ISR 调用。
- 当前 record 格式 128 字节：前 64 字节为参数及 CRC，后 32 字节提交标记，最后 32 字节保留擦除态。UID 绑定 MCU，带宽及配置版本不匹配的记录被拒绝；更换传感器或改变标定定义须重新测量并更新兼容性版本。

## 测试与构建

Flash 记录层与 BSP 专项已迁入正式 `tests/test_imu_store.c`、`tests/test_bsp_flash.c`，复用 `tests/stubs/mock_imu_flash.c/.h`，Flash HAL 专用桩位于 `tests/stubs/flash/main.h`。四种算法/标定组合的 INS 流程已由 `tests/test_imu_flow.c` 覆盖。正式入口默认共 52 个用例，不依赖 `tmp/`；原专项保留为历史记录。记录层与 BSP 使用真实业务实现，Flash 硬件操作由主机桩模拟。

```text
cmake -S tests -B build/host-tests -G Ninja -DCMAKE_C_COMPILER=C:/msys64/ucrt64/bin/gcc.exe
cmake --build build/host-tests
ctest --test-dir build/host-tests --output-on-failure
```

Windows 需将桌面 GCC 的 `bin` 加入当前进程 PATH。正式入口中，记录编解码/容错、Flash BSP，以及四种算法/标定组合的 INS 流程均通过。覆盖 768 种单 bit 数据/提交损坏、96 个模拟中断位置、格式/UID/配置不符、非法浮点/单位范围、序号回绕、ECC 扫描拒绝、IO 失败禁止擦写、擦除/各 word 编程失败、Flash 重新加锁和缓存处理、ISR 拒绝、无保存记录未就绪、启动读取、比赛请求拒绝、保存失败保留旧偏置，以及原温稳/运动/方差/超时检查。擦写期间重复请求被丢弃，加热先关闭，恢复后重置 INS 时基。

GCC 调试与比赛两种 ARM 固件构建通过。新增源码/头文件已同步 Keil，AC6 构建通过（0 errors / 0 warnings）；GCC/Keil 的应用 Flash 均限制为 768 KiB。上述构建结果是既有固件验证记录；本次迁移仅修改测试与文档，没有修改固件或重新烧录。主机故障注入不能代替真实掉电与 ECC 故障验收。

## 实板记录（2026-10-29）

用户确认电机已停机、板子放稳后测试。J-Link 先只读备份最后两个扇区，确认 256 KiB 全为擦除态，再下载新调试固件。初始为 IDLE、无保存值、姿态未就绪；人工写请求一次，观察温稳和采样，后续达到六窗口、30000 点、`state=4`、`saved=true`、姿态有效，硬件状态为 0。

本轮保存的候选零偏（传感器 XYZ，rad/s）：

| X | Y | Z |
| --- | --- | --- |
| -0.00209271186 | 0.00157453248 | -0.00451406045 |

Flash 备份中软件 CRC32 校验通过，仅槽 0 的前 96 字节发生写入，其余字节保持擦除态。随后依次验证调试固件复位、下载比赛固件并复位、比赛模式人工写请求被拒绝、比赛固件再次复位、重新下载调试固件。每次均加载同一组零偏并恢复姿态有效，没有自动采样标定。

上述切换前后的整个 256 KiB 参数区逐字节一致，SHA256：`4e06cc28300c72976cfd5aac13ec6c5653de41b057b453e330a0322d583a7a1a`。恢复后的板内固件为默认调试模式，`state=1`、`saved=true`、`valid=true`；比赛模式仅用于本轮读取和拒绝测试，没有将其宣称为比赛精度验收。

原始 Commander 日志、参数区备份、解析脚本和测试入口位于 `tmp/imu_flash_validation_20261029/`；日志和二进制备份以 `.gz` 原样压缩归档，解析器可直接读取压缩日志。脚本地址按本轮 ELF 获取，布局变化后不能直接复用。尚未物理断电重上电，也未进行擦写中物理掉电/ECC 故障注入；跨复位和跨固件保留已实测，掉电恢复边界以主机模拟为辅，后续须补硬件故障测试。参数长期漂移、转动响应和整车对抗仍需另行验收。
