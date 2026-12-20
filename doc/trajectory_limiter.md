# 轨迹限制器修复与使用

`User/Algorithm/trajectory_limiter.c/.h` 生成单轴、末速度为零的梯形或三角形位置目标。它是独立算法，不自动接入底盘或拨弹盘，不分配动态内存。保留原 XDU-IRobot MIT 声明。

## 修复了什么

旧版用下一拍速度乘 dt 更新位置，并在接近目标时截断速度或直接吸附位置。实测回归中，`max_vel=2`、`max_accel=4`、1 ms 更新，速度变化对应的最大加速度约为 17.23；运动中把目标改到当前位置会把速度从 2 直接清零。这些行为违背加速度限制。

新版使用每段恒加速度的解析解，第一拍位移为 `v*dt + 0.5*a*dt²`。相同回归最大加速度为 4；改到当前位置后的下一拍速度为 1.996，继续制动后再返回。无效限制不再替换成极小正数，数值错误不再跳到目标。

## 算法和边界

记当前位置为 x、速度为 v、目标为 g，正的限制为 V、A。先计算带方向的制动距离 `v*abs(v)/(2*A)`，以 `g-x` 相对于制动距离的位置确定规划方向。这样目标过近、目标在身后、初始速度背离目标都可按有限加速度处理。

在该方向下，尝试加速到 V、匀速、减速到零；行程不足时解三角形峰值 `sqrt(A*距离 + 初速度²/2)`。如果初速度已经超过新 V，先按 A 减速到 V。每次 update 从当前规划位置和速度重算，再按 dt 采样各段，dt 可以跨越段边界或整条轨迹。

- 目标在制动距离以内时，允许先越过目标再返回。位置限位需要由应用规划可行目标，不能靠到点清零同时保证加速度约束。
- 降低 V 时，已有速度可能暂时超过新 V，随后按 A 回落；直接裁剪会产生速度突变。
- 只限制速度和加速度，不限制 jerk；加速度可以在段边界改变。需要 S 曲线时应另行评估需求。
- 规划状态不是实测状态，不应每拍用 `reset_at()` 重置，否则速度连续性被主动打断。使能时可用实测位置重置，并确保机构已静止。
- 内部 double 减少大坐标小步累积丢失，接口仍用 float。输出量化仍然存在；采用合适单位和局部坐标，避免极大坐标配极小位移。不能把浮点接口理解为对全部有限数值组合的精度保证。
- 算法约束规划曲线，实际电机能否跟踪取决于闭环、负载和可用转矩。MCU 上计算耗时尚未测量。

## 接口变化

保留现有函数名，初始化及设置限制从 `void` 改为返回 `bool`；重置和设置目标原有的 `bool` 返回值继续保留。状态结构新增错误码，内部运动状态改为 double；需要重新编译依赖方。工程中当前没有业务调用点，README 示例和主机测试已同步。

| 操作 | 成功 | 失败 |
| --- | --- | --- |
| `init` | 位置、目标、速度归零 | false；对象初始化为不可更新的零状态，必须重新有效初始化 |
| `set_target` / `set_max_vel` / `set_max_accel` | 保留运动连续性、更新配置 | false；仅更新 status，保留数值字段 |
| `reset_at` | 位置和目标设为给定位置，速度归零 | false；仅更新 status，保留数值字段 |
| `update` | 返回规划位置 | NaN；仅更新 status，保留数值字段 |
| `is_at_target` | 有效状态、最近操作成功、位置误差严格小于容差且速度为零时返回 true | false |

V、A、dt 必须有限且严格为正；目标和重置位置必须有限。`status` 区分非法参数、无效状态和数值错误，记录最近一次修改/更新结果，不锁存；成功重试清为 OK。读取不改变 status。所有实例先检查初始化结果，避免并发修改；只读 getter 要求非空、已成功初始化的对象。输出非有限或超出 float 范围时报数值错误。

## 查阅的主要资料

以下为官方文档、原始实现和论文，查阅日期 2026-11-06。采用单轴分段运动学重新实现 C 接口，未引入大型依赖。

| 来源 | 核对内容与本项目取舍 |
| --- | --- |
| [WPILib 梯形轨迹文档](https://docs.wpilib.org/en/stable/docs/software/advanced-controls/controllers/trapezoidal-profiles.html)及 [2026.2.2 C++ 实现](https://github.wpilib.org/allwpilib/docs/release/cpp/_trapezoid_profile_8h_source.html) | 约束、位置/速度状态、按时间采样。实现会裁剪初始超速，本项目降低限速时保留速度连续性，因此没有直接移植该行为。 |
| [ODrive trapTraj.cpp](https://github.com/odriverobotics/ODrive/blob/master/Firmware/MotorControl/trapTraj.cpp)及 [原仓库测试](https://github.com/odriverobotics/ODrive/blob/master/Firmware/Tests/test_trap_traj.cpp) | 制动点决定方向、任意初始速度、超速减速、目标过近时反向返回，以及三角形/梯形分段计算。 |
| [Ruckig README](https://github.com/pantor/ruckig/blob/main/README.md)及 [RSS 2021 论文](https://arxiv.org/abs/2105.04830) | 显式输入校验、错误结果、数值尺度，以及 jerk 约束的额外复杂度。本项目仅需 V/A 约束，未引入 Ruckig。 |

另外核对了本地原参考 H7 模板和 Taproot 的 Ramp；简单速度斜坡不能替代具有末速度条件的位置轨迹。

## 验证入口

`tests/test_trajectory.c` 编译真实算法，使用独立的整段静止到静止解析解对照 72 组轨迹；另按速度变化和积分位移的不等式检查物理约束。动态改目标测试不把生产实现复制成测试预期。

覆盖正反向、短/长行程、抖动 dt、跨段采样、运动中改到当前位置、向后改目标、降低 V/A、20000 步确定性随机修改、大坐标小步、实例隔离、非法参数、异常后重试和数值溢出时状态保持。

```powershell
cmake --build build/host-tests --target trajectory_tests
ctest --test-dir build/host-tests -R '^trajectory_limiter$' --output-on-failure
```

主机测试验证给定场景下的规划计算；固件构建验证编译链接。两者均不代表实机实时性和机构跟踪已经验收。

2026-11-06 验证结果：默认 55 项主机回归全部通过；ARM GCC Debug 和 Keil ARMClang 6.22 构建通过，Keil 报告 0 错误、0 警告。未下载固件或进行实板测试。
