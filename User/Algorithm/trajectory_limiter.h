/*
  Copyright (c) 2026 XDU-IRobot

  Permission is hereby granted, free of charge, to any person obtaining a copy
  of this software and associated documentation files (the "Software"), to deal
  in the Software without restriction, including without limitation the rights
  to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
  copies of the Software, and to permit persons to whom the Software is
  furnished to do so, subject to the following conditions:

  The above copyright notice and this permission notice shall be included in all
  copies or substantial portions of the Software.

  THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
  IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
  FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
  AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
  LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
  OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
  SOFTWARE.
*/

/** @file trajectory_limiter.h
 *  @brief 轨迹限制器的纯 C 接口，无动态内存和平台依赖。
 */
#ifndef TRAJECTORY_LIMITER_H
#define TRAJECTORY_LIMITER_H

#include <stdbool.h>

#ifdef __cplusplus
extern "C"
{
#endif

#define TRAJECTORY_LIMITER_DEFAULT_TOLERANCE 1e-6f

typedef enum
{
    TRAJECTORY_LIMITER_OK,
    TRAJECTORY_LIMITER_INVALID_ARGUMENT,
    TRAJECTORY_LIMITER_INVALID_STATE,
    TRAJECTORY_LIMITER_NUMERIC_ERROR,
} TrajectoryLimiterStatus;

/** 先检查 trajectory_limiter_init 的返回值；每个实例独立保存状态，无动态分配。
 *  通过 set_target/reset_at/set_max_vel/set_max_accel 接口修改配置，勿直接修改状态。
 *  输出是规划值，不是传感器测量值；需要时由应用显式接入 PID 目标。
 *  内部位置/速度使用 double，避免较大坐标下每个小步被 float 舍入吞掉；接口仍输出 float。
 *  status 是最近一次修改/更新的结果，不锁存；读取接口不改变它。实例不可被并发修改。
 */
typedef struct
{
    float                   max_vel;
    float                   max_accel;
    double                  current_pos;
    double                  target_pos;
    double                  current_vel;
    TrajectoryLimiterStatus status;
} TrajectoryLimiter;

/** 初始化到位置 0、速度 0；限制须为有限正数，否则返回 false 并初始化为不可更新的零状态。
 *  max_vel 单位为位置/秒，max_accel 单位为位置/秒²。
 *  limiter 为 NULL 返回 false；初始化失败须使用有效参数重新初始化。
 */
bool trajectory_limiter_init(TrajectoryLimiter *limiter, float max_vel, float max_accel);

/** 设置有限目标；失败返回 false，仅改变 status，保留数值状态。 */
bool trajectory_limiter_set_target(TrajectoryLimiter *limiter, float target);

/** 重置当前位置和目标到有限的 position，速度归零；失败仅改变 status，保留数值状态。 */
bool trajectory_limiter_reset_at(TrajectoryLimiter *limiter, float position);

/** 从当前规划状态生成到目标且末速度为零的梯形/三角形轨迹，推进 dt 秒并返回位置。
 *  dt 须为有限正数，可跨越多个加减速段。错误返回 NaN，status 说明原因，数值状态不变。
 *  加速度始终限幅；降低速度上限时允许现有超速逐渐消退，不瞬间裁剪速度。
 *  目标改变且制动距离不足时，会越过目标再返回，不能同时保证不越界和加速度限幅。
 *  本模块不限制 jerk，不保证实际机构跟踪。规划结果超出 float 输出范围时报数值错误。
 */
float trajectory_limiter_update(TrajectoryLimiter *limiter, float dt);

/** 同时要求有效状态、status 为 OK、位置误差严格小于 tolerance 和规划速度为零；无效容差返回 false。
 *  C 无默认参数，可传 TRAJECTORY_LIMITER_DEFAULT_TOLERANCE。
 */
bool trajectory_limiter_is_at_target(const TrajectoryLimiter *limiter, float tolerance);

/** 限制须为有限正数；失败返回 false，仅改变 status，保留原配置和运动状态。 */
bool trajectory_limiter_set_max_vel(TrajectoryLimiter *limiter, float max_vel);
bool trajectory_limiter_set_max_accel(TrajectoryLimiter *limiter, float max_accel);
/* 只读 getter 要求非空、已成功初始化的实例。 */
float trajectory_limiter_current_position(const TrajectoryLimiter *limiter);
float trajectory_limiter_current_velocity(const TrajectoryLimiter *limiter);
float trajectory_limiter_target_position(const TrajectoryLimiter *limiter);
float trajectory_limiter_max_vel(const TrajectoryLimiter *limiter);
float trajectory_limiter_max_accel(const TrajectoryLimiter *limiter);

#ifdef __cplusplus
}
#endif

#endif // TRAJECTORY_LIMITER_H
