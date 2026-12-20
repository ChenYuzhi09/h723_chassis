#ifndef YAW_BENCH_TYPES_H
#define YAW_BENCH_TYPES_H

#include "trajectory_limiter.h"
#include "yaw_control.h"

typedef enum
{
    YAW_BENCH_OFF,
    YAW_BENCH_REMOTE,
    YAW_BENCH_DEBUG,
} YawBenchMode;

typedef enum
{
    YAW_DEBUG_IDLE,
    YAW_DEBUG_RUNNING,
    YAW_DEBUG_FINISHED,
    YAW_DEBUG_STOPPED,
    YAW_DEBUG_REJECTED,
} YawDebugStatus;

enum
{
    YAW_DEBUG_REQUEST_POSITIVE    = 1U,
    YAW_DEBUG_REQUEST_NEGATIVE    = 2U,
    YAW_DEBUG_REQUEST_STOP        = 3U,
    YAW_DEBUG_REQUEST_POSITIVE_FF = 4U,
    YAW_DEBUG_REQUEST_NEGATIVE_FF = 5U,
    YAW_DEBUG_REQUEST_POSITIVE_FOLLOW = 6U,
    YAW_DEBUG_REQUEST_NEGATIVE_FOLLOW = 7U,
    YAW_DEBUG_REQUEST_POSITIVE_FOLLOW_WIDE = 8U,
    YAW_DEBUG_REQUEST_NEGATIVE_FOLLOW_WIDE = 9U,
};

typedef struct
{
    YawDebugStatus    status;
    uint32_t          started_ms;
    float             target_deg;
    float             start_deg;
    float             follow_step_deg;
    bool              inertia_ff_enabled;
    TrajectoryLimiter inertia_profile;
} YawDebugControl;

/* 调试器写一次请求，由控制任务取走；0 表示没有请求。 */
extern volatile uint32_t yaw_debug_request;

/* 返回本拍的 Yaw 模式（关闭、遥控或调试）。shaft_offset_rad 为电机相对车头零位的最短角差。 */
YawBenchMode yaw_control_mode_select(const YawInput *input, bool remote_selected, bool debug_selected,
                                         bool debug_feedback_ready, bool follow_ready, float shaft_offset_rad, uint32_t now_ms);

/* 为本拍准备控制输入，返回选定来源，供调用方更新采样与控制状态。 */
YawBenchMode yaw_control_prepare_input(YawInput *input, bool remote_selected, bool debug_motor_ready,
                                          bool follow_ready,
                                          float motor_position_rad, float shaft_zero_rad, int16_t yaw_stick, uint32_t now_ms);

#endif
