# IMU 使用：标定一次，以后上电读取

**调试时手动标定，成功后自动保存。比赛时读取保存值，禁止重新标定。**

在 `config.h` 中，`INS_ALGORITHM_DEFAULT` 选择 VQF 或 EKF，`IMU_CALIBRATION_MODE_DEFAULT` 选择零偏来源及手动校准权限。默认组合为 VQF 和 `IMU_CALIBRATION_FLASH_CALIBRATE`。切换算法后仍可读取同一份本板 Flash 零偏。

Watch 中 `ins_info.control.angle_rad` 和 `ins_info.control.angle_deg` 分别提供按底盘安装轴映射后的弧度和度，字段为 `pitch`、`yaw`、`roll`。`ins_info.imu.euler_zyx_rad` 是 IMU 坐标系的标准欧拉角。

## 第一次标定

1. 断开电机动力或电机 CAN，把主控板放稳。
2. 打开 [User/App/config.h](../User/App/config.h)，确认 `IMU_CALIBRATION_MODE_DEFAULT` 是 `IMU_CALIBRATION_FLASH_CALIBRATE`；编译并下载。在 Ozone 打开 [imu.jdebug](../tools/ozone/imu.jdebug)，让程序运行。
3. 在 Ozone 的 **Console** 输入一次：

   ```c
   Script.Exec("ImuCalibrate");
   ```

4. 保持不动，等待 `ins_calibration_info.state=4`、`ins_calibration_info.saved=true`、`ins_info.valid=true`。这表示**标定成功，并已保存**。升温和采样需要一段时间，最多等 120 秒。

**不需要抄零偏，也不需要手动改三个参数。复位和断电后仍可读取。**

标定后先记录几分钟静止漂移，并在多次上电后复查，确认满足本车精度要求。保存成功只证明参数存好了。

## 切到比赛配置

1. 将 `config.h` 中这一行改为：

   ```c
   #define IMU_CALIBRATION_MODE_DEFAULT IMU_CALIBRATION_FLASH_ONLY
   ```

2. 重新编译、下载并复位。
3. 确认 `ins_calibration_info.state=0`、`ins_calibration_info.saved=true`、`ins_info.valid=true`。

完成后，启动直接使用之前保存的零偏。对抗、停车或收到标定请求都不会重新标定。

以后要重新标定：停机，把开关改回 `IMU_CALIBRATION_FLASH_CALIBRATE`，重新编译下载，再执行一次 `ImuCalibrate`。

**模式切换要重新编译下载，CLion 的 Debug / Release 不代替这个开关。**

## 使用手填零偏

在 `config.h` 选择 `IMU_CALIBRATION_MODE_DEFAULT` 为 `IMU_CALIBRATION_FIXED_OFFSET`，将本板静止时扣零偏前的 XYZ 角速度均值填入 `IMU_FIXED_GYRO_OFFSET_*_RAD_S`，单位 rad/s。文件中的历史值需按板核对。重新编译下载后，固件跳过 Flash 零偏读取，忽略标定请求。

应用成功时 `ins_calibration_info.state=0`、`ins_calibration_info.saved=false`、`bmi088_info.offsets_init=true`。若出现 `state=5`，检查传感器初始化和三个宏的值。每轴必须有限且绝对值不超过 `IMU_CALIBRATION_MAX_GYRO_RAD_S`。

## 每次赛前（Flash 模式）

上电 → 预热到约 40℃并稳定 → 确认 `saved=true`、`valid=true`、`quaternion_info.fault=false` → 静止检查漂移是否符合本车要求。

不用每次重新标定。比赛中不标定。

## 不正常时

| `ins_calibration_info.state` | 意思 / 处理 |
| --- | --- |
| `1` | 调试模式等待请求；已有保存值时也能正常解算 |
| `2` | 等温度稳定，继续放稳 |
| `3` | 正在采样，继续放稳 |
| `5` | 标定失败；排查温度、振动或传感器故障后重新请求 |
| `6` | 比赛模式没有有效保存值，姿态未就绪；先切回调试模式标定 |
| `7` | 保存失败；保留旧参数，不能当成本轮成功 |

温控和标定必须让 CPU 持续运行。当前模板没有整车电机安全门，姿态无效不代表电机一定停机。

下载时保留参数区：普通应用下载已实测可保留；**整片擦除会清掉 Flash 零偏，使用 Flash 模式时需要重新标定**。

接线、编译产物与曲线导出见 [Ozone 指南](ozone_imu_capture.md)；详细实现与测试见 [Flash 保存说明](imu_flash_storage.md)。
