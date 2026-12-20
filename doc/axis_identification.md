# 自动单轴辨识

自动试车固件从固定角度叠加零直流的伪随机力矩序列，记录命令力矩、驱动回报力矩、轴速度和各自接收时刻。离线计算等效惯量 $J$、黏性阻尼 $B$ 和常力矩偏置。通用试验收发与拟合独立于电机，当前实车适配接的是 H723 的 DM4310 Yaw 和 F407 转发的云台惯导。换轴时由适配层统一坐标与轴侧单位，并配置起步范围、运动范围、力矩和采样周期。有明显随角度变化的重力时，先补偿或使用包含重力项的模型。

## 构建和采集

在 `h723_chassis/CubeMX` 下用 STM32 GNU 工具链构建专用固件：

```powershell
cmake --preset Debug -B build/axis-identification-debug -DH723_AXIS_IDENTIFICATION_BENCH=ON
cmake --build build/axis-identification-debug
```

使用 `build/axis-identification-debug/dm_mc02.elf`。这个选项默认关闭，普通构建继续跑整车控制。台架固件只做 Yaw 识别，四轮持续下发零电流。F407 保持提供 Yaw IMU，遥控链路保持离线。夹持底盘，把 Yaw 摆到机械零位附近并停稳，保持云台当前装配不变。

在 H723 Watch 把 `yaw_identification_run` 设为 `1`，固件锁存当时的实测航向，用现有手动双环保持，叠加 ±0.20 N·m 激励，总力矩限幅 ±1.0 N·m。完整试验 10.08 s，每 10 ms 记录一次。轨迹超限、反馈断流、遥控接入、驱动反馈失效或力矩报文入队失败会终止本轮，之后周期发送零力矩。手动取消写 `0`，重复试验须先写 `0` 再写 `1`。记录在 RAM 中，复位前导出。

| Watch 字段 | 读数 |
|---|---|
| `yaw_identification.status` | 0 等待，1 运行，2 完成，3 手动停止，4 输入不可用，5 起步角度或速度超范围，6 行程超限，7 速度超限，8 控制周期中断，9 试验配置无效 |
| `yaw_identification.count` | 有效样本数，完整一轮约 1008 |
| `yaw_identification_samples` | 样本数组，记录 `count` 个，每个 32 字节 |

起步要求相对机械零位在 ±0.35 rad 且角速度不超过 0.15 rad/s，运行边界分别为 ±0.60 rad 和 1.5 rad/s。它们是当前 Yaw 的试车配置，使用前核对装配限位。用完成后的记录做拟合，中止记录可用于查原因。

## 惯量前馈对照

烧录带对照功能的台架 ELF 后，在相同的固定底盘与遥控离线条件下，将 `yaw_identification_run` 先写 `0`，再写 `2`。如遇状态 `10`，表示某一段开始时实际角度距离共同起点超过 1°，或角速度超过 0.15 rad/s。将云台停稳后再启动。

固件锁存一次起始角，以同一套视觉双环和角速度前馈运行两遍 ±4° 往复轨迹。两遍都先保持起点，再运行 4 秒轨迹。第一遍惯量前馈为 0，第二遍使用启动时锁存的 `yaw_ab_trial_inertia_kg_m2`，默认 0.035 kg·m²。两遍使用相同的 ±1.0 N·m 总力矩上限。下一轮开始前可以调整候选惯量，试验中改值不会影响这一轮。

等 `yaw_identification.status = 2` 后读取 `yaw_ab_result[0]` 和 `yaw_ab_result[1]`。两项依次为关闭和开启惯量前馈，包含起点误差、有效采样数、角度 RMS 和峰值误差、峰值力矩与限幅次数。`yaw_ab_used_inertia_kg_m2` 为本轮实际使用的惯量。此模式直接在板上汇总指标，可以用几项 Watch 变量读取结果。它与辨识模式共用试验状态，开始前先导出上次辨识数据。

正式固件的手动摇杆和视觉 Yaw 轨迹共用 `0.035 kg·m²`，在 `User/App/config.h` 中设置。视觉台架对照中，角度 RMS 误差从 0.802° 降为 0.707°，两遍均未触及试验力矩限幅。Watch 中可通过 `yaw_control.feedforward.inertia_kg_m2` 调整惯量，填 0 关闭前馈。通过 `yaw_control.output.accel_ff_nm` 查看限幅前的前馈力矩。

## 静摩擦起动力矩

使用同一台架固件，保持摇杆输入离线、底盘固定，确保机械零位附近双向有活动空间。每次先写 `yaw_identification_run=0`，重新将 Yaw 放回同一角度附近停稳，再写 `3` 测正向、`4` 测反向。起动测试先保持零力矩 300 ms。零力矩静止窗用编码器位移检查是否窜动，位移达到 0.0015 rad 即中止。随后以 0.05 N·m/s 缓升，测试上限约 0.45 N·m。方向一致的编码器位移和 IMU 角速度同时过阈值并维持 20 ms 后记录结果并清零输出。状态 `2` 表示捕获起动，`10` 表示起步未停稳，`11` 表示到达力矩上限仍未确认起动。其他中止条件沿用台架的反馈、行程和速度检查。

读 `yaw_breakaway_result[0]`（正向）和 `[1]`（反向）的 `command_nm`、`feedback_nm`。两者都按控制轴正方向带符号，比较大小时取绝对值。只使用捕获成功的轮次，结果在 RAM 中，复位前记录。这里测到的是本装配和该起点下的等效起动力矩。

正式固件使用实测反馈力矩的圆整值，正向 +0.173 N·m、反向 −0.134 N·m。参数在 `User/App/config.h`。当速度环确实需要同向驱动力矩时，按目标速度和关节相对速度渐入、退出补偿，达到 0.060 rad/s 后补偿为零。叠加后的力矩沿用速度环总限幅。`yaw_control.output.breakaway_nm` 可查看当拍补偿值。

## 正反向低速运行力矩

在相同台架和反馈条件下，将 Yaw 放在机械零位附近（±0.10 rad）并停稳。先写 `yaw_identification_run=0`，再写 `5` 测正向。完成后写回 `0`，手动回到同一位置并停稳，再写 `6` 测反向。每次依次运行 0.075、0.125 rad/s，两档各 2 s，前 0.5 s 平滑升速，最后 1 s 统计。总力矩限幅 0.5 N·m，实测速度达到 0.30 rad/s 时中止，原台架反馈和行程保护继续生效。

模式 `5/6` 的台架速度环启用积分，积分力矩限幅为 ±0.22 N·m。状态 `2` 表示两档通过速度检查，状态 `12` 表示至少一档未通过。每档约 100 点，至少需要 90 点，其中至少 90% 的实测速度需落在目标 ±0.02 rad/s 内，平均速度也须在该范围内。

读 `yaw_friction_result[方向][速度档]`，方向 `0` 正向、`1` 反向，速度档 `0` 低速、`1` 较高速。记录 `samples`、`tracking_samples`、`mean_rate_rad_s`、`mean_feedback_nm` 和 `mean_command_nm`。原始录波保存在 `yaw_identification_samples`，下轮开始会覆盖。

## 导出和拟合

试验结束后，在调试器暂停目标后，用 GDB 导出有效样本：

```text
dump binary memory yaw-run.bin &yaw_identification_samples[0] &yaw_identification_samples[yaw_identification.count]
```

每行字段依次是 `time_ms, motion_rx_ms, torque_rx_ms, position_rad, rate_rad_s, command_nm, feedback_nm, excitation_nm`。前三项为无符号 32 位毫秒时间戳，其余为 32 位浮点，均为小端。也可导出为同名 CSV 列。两个接收时间记录的是报文到达时刻，传感器内部和驱动延迟仍须结合数据验证。

在 `h723_chassis` 下运行：

```powershell
python tools/sysid/fit_axis_identification.py yaw-run.bin --basis feedback --csv yaw-run.csv
python tools/sysid/fit_axis_identification.py yaw-run.csv --basis command
```

脚本用积分式回归避免直接对速度逐拍微分，同时输出两半段的参数和互相验证的误差。命令口径可用 `--command-delay-ms` 考察已知的固定输入延迟。两种口径都受各自扭矩标度影响，报告等效参数。挑一轮独立复测核对 $J$，若前后半段阻尼差异明显，先检查低速摩擦、时序和激励。实车通过前馈开关对照后再写入正式参数。

角速度前馈增益 1 是 `rad/s` 到 `rad/s` 的单位增益。角度误差为零时，参考以 0.5 rad/s 转动，速度环目标应直接包含这 0.5 rad/s。惯量 $J$ 则把角加速度转换成力矩，需要按实际机构辨识。
