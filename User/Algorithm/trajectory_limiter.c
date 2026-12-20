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

/**
 * @file  trajectory_limiter.c
 * @brief 轨迹限制器
 */

#include "trajectory_limiter.h"
#include <float.h>
#include <math.h>
#include <stddef.h>

static bool limits_valid(float velocity, float acceleration)
{
    return isfinite(velocity) && velocity > 0.0f && isfinite(acceleration) && acceleration > 0.0f;
}

static bool state_valid(const TrajectoryLimiter *limiter)
{
    return limiter != NULL && limits_valid(limiter->max_vel, limiter->max_accel)
           && isfinite(limiter->current_pos) && fabs(limiter->current_pos) <= FLT_MAX
           && isfinite(limiter->target_pos) && fabs(limiter->target_pos) <= FLT_MAX
           && isfinite(limiter->current_vel) && fabs(limiter->current_vel) <= FLT_MAX;
}

static bool reject(TrajectoryLimiter *limiter, TrajectoryLimiterStatus status)
{
    if (limiter != NULL)
    {
        limiter->status = status;
    }
    return false;
}

bool trajectory_limiter_init(TrajectoryLimiter *limiter, float max_vel, float max_accel)
{
    if (limiter == NULL)
    {
        return false;
    }
    *limiter = (TrajectoryLimiter) { 0 };
    if (!limits_valid(max_vel, max_accel))
    {
        return reject(limiter, TRAJECTORY_LIMITER_INVALID_ARGUMENT);
    }
    limiter->max_vel   = max_vel;
    limiter->max_accel = max_accel;
    return true;
}

bool trajectory_limiter_set_target(TrajectoryLimiter *limiter, float target)
{
    if (!isfinite(target))
    {
        return reject(limiter, TRAJECTORY_LIMITER_INVALID_ARGUMENT);
    }
    if (!state_valid(limiter))
    {
        return reject(limiter, TRAJECTORY_LIMITER_INVALID_STATE);
    }
    limiter->target_pos = target;
    limiter->status     = TRAJECTORY_LIMITER_OK;
    return true;
}

bool trajectory_limiter_reset_at(TrajectoryLimiter *limiter, float position)
{
    if (limiter == NULL || !isfinite(position))
    {
        return reject(limiter, TRAJECTORY_LIMITER_INVALID_ARGUMENT);
    }
    if (!limits_valid(limiter->max_vel, limiter->max_accel))
    {
        return reject(limiter, TRAJECTORY_LIMITER_INVALID_STATE);
    }
    limiter->current_pos = limiter->target_pos = position;
    limiter->current_vel                       = 0.0;
    limiter->status                            = TRAJECTORY_LIMITER_OK;
    return true;
}

float trajectory_limiter_update(TrajectoryLimiter *limiter, float dt)
{
    if (!isfinite(dt) || dt <= 0.0f)
    {
        reject(limiter, TRAJECTORY_LIMITER_INVALID_ARGUMENT);
        return NAN;
    }
    if (!state_valid(limiter))
    {
        reject(limiter, TRAJECTORY_LIMITER_INVALID_STATE);
        return NAN;
    }

    /* 先以停止点选择运动方向；目标过近或已在身后时，允许制动越过后返回。
     * 每周期从当前规划状态重新计算，终端速度固定为零，无位置/速度吸附。 */
    const double a               = limiter->max_accel;
    const double limit           = limiter->max_vel;
    const double distance        = limiter->target_pos - limiter->current_pos;
    const double stop_distance   = limiter->current_vel * fabs(limiter->current_vel) / (2.0 * a);
    const double direction       = distance >= stop_distance ? 1.0 : -1.0;
    const double travel          = direction * distance;
    const double velocity        = direction * limiter->current_vel;
    const double ramp_accel      = velocity > limit ? -a : a;
    double       peak            = limit;
    double       ramp_time       = (peak - velocity) / ramp_accel;
    double       ramp_distance   = (velocity + peak) * ramp_time * 0.5;
    double       cruise_distance = travel - ramp_distance - peak * (peak / a) * 0.5;

    if (velocity <= limit && cruise_distance < 0.0)
    {
        /* 短行程为三角形速度曲线；非负截断只消除停止点附近的舍入误差。 */
        peak            = sqrt(fmax(0.0, fma(a, travel, 0.5 * velocity * velocity)));
        peak            = fmax(velocity, fmin(peak, limit));
        ramp_time       = (peak - velocity) / a;
        ramp_distance   = (velocity + peak) * ramp_time * 0.5;
        cruise_distance = 0.0;
    }
    const double cruise_time = peak > 0.0 ? fmax(0.0, cruise_distance) / peak : 0.0;
    const double end_cruise  = ramp_time + cruise_time;
    const double end_time    = end_cruise + peak / a;
    const double time        = dt;
    double       position, next_velocity;
    if (time < ramp_time)
    {
        position      = limiter->current_pos + direction * (velocity + 0.5 * ramp_accel * time) * time;
        next_velocity = direction * (velocity + ramp_accel * time);
    }
    else if (time < end_cruise)
    {
        position      = limiter->current_pos + direction * (ramp_distance + peak * (time - ramp_time));
        next_velocity = direction * peak;
    }
    else if (time < end_time)
    {
        const double remaining = end_time - time;
        position               = limiter->target_pos - direction * 0.5 * a * remaining * remaining;
        next_velocity          = direction * a * remaining;
    }
    else
    {
        position      = limiter->target_pos;
        next_velocity = 0.0;
    }
    if (!isfinite(position) || fabs(position) > FLT_MAX || !isfinite(next_velocity) || fabs(next_velocity) > FLT_MAX)
    {
        reject(limiter, TRAJECTORY_LIMITER_NUMERIC_ERROR);
        return NAN;
    }
    limiter->current_pos = position;
    limiter->current_vel = next_velocity;
    limiter->status      = TRAJECTORY_LIMITER_OK;
    return (float) position;
}

bool trajectory_limiter_is_at_target(const TrajectoryLimiter *limiter, float tolerance)
{
    return state_valid(limiter) && limiter->status == TRAJECTORY_LIMITER_OK
           && isfinite(tolerance) && tolerance > 0.0f && limiter->current_vel == 0.0
           && fabs(limiter->target_pos - limiter->current_pos) < tolerance;
}

bool trajectory_limiter_set_max_vel(TrajectoryLimiter *limiter, float max_vel)
{
    if (!isfinite(max_vel) || max_vel <= 0.0f)
    {
        return reject(limiter, TRAJECTORY_LIMITER_INVALID_ARGUMENT);
    }
    if (!state_valid(limiter))
    {
        return reject(limiter, TRAJECTORY_LIMITER_INVALID_STATE);
    }
    /* 降低上限不直接裁剪现有速度，下一次 update 按加速度限制减速。 */
    limiter->max_vel = max_vel;
    limiter->status  = TRAJECTORY_LIMITER_OK;
    return true;
}

bool trajectory_limiter_set_max_accel(TrajectoryLimiter *limiter, float max_accel)
{
    if (!isfinite(max_accel) || max_accel <= 0.0f)
    {
        return reject(limiter, TRAJECTORY_LIMITER_INVALID_ARGUMENT);
    }
    if (!state_valid(limiter))
    {
        return reject(limiter, TRAJECTORY_LIMITER_INVALID_STATE);
    }
    limiter->max_accel = max_accel;
    limiter->status    = TRAJECTORY_LIMITER_OK;
    return true;
}

float trajectory_limiter_current_position(const TrajectoryLimiter *limiter)
{
    return (float) limiter->current_pos;
}

float trajectory_limiter_current_velocity(const TrajectoryLimiter *limiter)
{
    return (float) limiter->current_vel;
}

float trajectory_limiter_target_position(const TrajectoryLimiter *limiter)
{
    return (float) limiter->target_pos;
}

float trajectory_limiter_max_vel(const TrajectoryLimiter *limiter)
{
    return limiter->max_vel;
}

float trajectory_limiter_max_accel(const TrajectoryLimiter *limiter)
{
    return limiter->max_accel;
}
