/* 2026-12-06 旧 Yaw 阶跃、车头跟随和惯量前馈试验，仅供主机回归。 */
#define YAW_DEBUG_DURATION_MS          1000U
#define YAW_DEBUG_TARGET_STEP_DEG      10.0f
#define YAW_DEBUG_START_WINDOW_RAD     0.35f
#define YAW_DEBUG_RUN_WINDOW_RAD       0.60f
#define YAW_DEBUG_START_MAX_RATE_RAD_S 0.15f
#define YAW_DEBUG_TORQUE_LIMIT_NM      1.0f
#define YAW_DEBUG_FOLLOW_LIMIT_NM      2.0f
#define YAW_DEBUG_FOLLOW_STEP_DEG      15.0f
#define YAW_DEBUG_FOLLOW_WIDE_STEP_DEG 45.0f
#define YAW_DEBUG_FOLLOW_RATE_DEG_S    60.0f
#define YAW_DEBUG_FOLLOW_HOLD_MS       8000U
#define YAW_CONTROL_PERIOD_S           0.001f
#define YAW_BENCH_STICK_RATE_DEG_S_PER_COUNT (-0.4f)
/* 2026-11-28 同一装配正反向实测的轴端等效惯量试验值。 */
#define YAW_DEBUG_INERTIA_KG_M2   0.071f
#define YAW_DEBUG_FF_RATE_RAD_S   1.2f
#define YAW_DEBUG_FF_ACCEL_RAD_S2 6.0f

volatile uint32_t yaw_debug_request;
static YawDebugControl yaw_bench_debug;
static YawBenchMode yaw_bench_mode;
static float yaw_bench_torque_ff_nm;

/* 2026-11-27 处理调试请求和退出条件；一次请求只启动一次有限角度试验。 */
YawBenchMode yaw_control_mode_select(const YawInput *input, bool remote_selected, bool debug_selected,
                                         bool debug_feedback_ready, bool follow_ready, float shaft_offset_rad, uint32_t now_ms)
{
    YawDebugControl *debug   = &yaw_bench_debug;
    const uint32_t   request = yaw_debug_request;
    if (request != 0U)
    {
        yaw_debug_request = 0U;
    }
    const bool inside_window = fabsf(shaft_offset_rad) < YAW_DEBUG_RUN_WINDOW_RAD;
    if (debug->status == YAW_DEBUG_RUNNING)
    {
        const bool follow = debug->follow_step_deg != 0.0f;
        if (!debug_selected || !debug_feedback_ready || !inside_window || (follow && !follow_ready) ||
            request == YAW_DEBUG_REQUEST_STOP)
        {
            debug->status = YAW_DEBUG_STOPPED;
            return YAW_BENCH_OFF;
        }
        const uint32_t elapsed_ms = now_ms - debug->started_ms;
        const uint32_t ramp_ms = (uint32_t) (fabsf(debug->follow_step_deg) * 1000.0f / YAW_DEBUG_FOLLOW_RATE_DEG_S);
        const uint32_t duration_ms = follow ? ramp_ms + YAW_DEBUG_FOLLOW_HOLD_MS : YAW_DEBUG_DURATION_MS;
        if (elapsed_ms >= duration_ms)
        {
            debug->status = YAW_DEBUG_FINISHED;
            return YAW_BENCH_OFF;
        }
        if (follow)
        {
            const float ramp = fminf((float) elapsed_ms / (float) ramp_ms, 1.0f);
            debug->target_deg = remainderf(debug->start_deg + debug->follow_step_deg * ramp, 360.0f);
        }
        return YAW_BENCH_DEBUG;
    }

    const bool wide_follow = request == YAW_DEBUG_REQUEST_POSITIVE_FOLLOW_WIDE ||
                             request == YAW_DEBUG_REQUEST_NEGATIVE_FOLLOW_WIDE;
    const bool follow = wide_follow || request == YAW_DEBUG_REQUEST_POSITIVE_FOLLOW || request == YAW_DEBUG_REQUEST_NEGATIVE_FOLLOW;
    const bool positive = request == YAW_DEBUG_REQUEST_POSITIVE || request == YAW_DEBUG_REQUEST_POSITIVE_FF ||
                          request == YAW_DEBUG_REQUEST_POSITIVE_FOLLOW || request == YAW_DEBUG_REQUEST_POSITIVE_FOLLOW_WIDE;
    const bool negative = request == YAW_DEBUG_REQUEST_NEGATIVE || request == YAW_DEBUG_REQUEST_NEGATIVE_FF ||
                          request == YAW_DEBUG_REQUEST_NEGATIVE_FOLLOW || request == YAW_DEBUG_REQUEST_NEGATIVE_FOLLOW_WIDE;
    if (positive || negative)
    {
        const bool near_center = fabsf(shaft_offset_rad) <= YAW_DEBUG_START_WINDOW_RAD;
        const bool stationary  = fabsf(input->gyro_rad_s) <= YAW_DEBUG_START_MAX_RATE_RAD_S;
        if (yaw_bench_mode == YAW_BENCH_OFF && debug_selected && debug_feedback_ready && near_center &&
            stationary && (!follow || follow_ready))
        {
            const float direction = positive ? 1.0f : -1.0f;
            const float step      = direction * YAW_DEBUG_TARGET_STEP_DEG;
            const bool  inertia_ff = request == YAW_DEBUG_REQUEST_POSITIVE_FF || request == YAW_DEBUG_REQUEST_NEGATIVE_FF;
            if (inertia_ff && (!trajectory_limiter_init(&debug->inertia_profile, YAW_DEBUG_FF_RATE_RAD_S, YAW_DEBUG_FF_ACCEL_RAD_S2) || !trajectory_limiter_set_target(&debug->inertia_profile, step * DEGREES_TO_RADIANS)))
            {
                debug->status = YAW_DEBUG_REJECTED;
                return YAW_BENCH_OFF;
            }
            debug->inertia_ff_enabled = inertia_ff;
            debug->start_deg          = input->angle_deg;
            const float follow_step_deg = wide_follow ? YAW_DEBUG_FOLLOW_WIDE_STEP_DEG : YAW_DEBUG_FOLLOW_STEP_DEG;
            debug->follow_step_deg    = follow ? direction * follow_step_deg : 0.0f;
            debug->target_deg         = remainderf(input->angle_deg + (follow ? 0.0f : step), 360.0f);
            debug->started_ms         = now_ms;
            debug->status             = YAW_DEBUG_RUNNING;
            return YAW_BENCH_DEBUG;
        }
        debug->status = YAW_DEBUG_REJECTED;
    }
    return remote_selected ? YAW_BENCH_REMOTE : YAW_BENCH_OFF;
}

/* 2026-12-02 根据调试条件选择 Yaw 输入来源，并写入本拍的角度或角速度目标。 */
YawBenchMode yaw_control_prepare_input(YawInput *input, bool remote_selected, bool debug_motor_ready,
                                          bool follow_ready,
                                          float motor_position_rad, float shaft_zero_rad, int16_t yaw_stick, uint32_t now_ms)
{
    const bool debug_feedback_ready = debug_motor_ready && input->received &&
                                      !input->imu_stale && !input->vision &&
                                      (uint32_t) (now_ms - input->last_update_ms) < YAW_INPUT_TIMEOUT_MS;
    const float shaft_offset_rad = debug_feedback_ready
                                       ? remainderf(motor_position_rad - shaft_zero_rad, 2.0f * PI)
                                       : 0.0f;
    const YawBenchMode source =
        yaw_control_mode_select(input, remote_selected, debug_motor_ready,
                                debug_feedback_ready, follow_ready, shaft_offset_rad, now_ms);
    if (remote_selected && (yaw_stick < -REMOTE_STICK_DEADBAND || yaw_stick > REMOTE_STICK_DEADBAND))
    {
        input->target_rate_rad_s = yaw_stick * YAW_BENCH_STICK_RATE_DEG_S_PER_COUNT * DEGREES_TO_RADIANS;
    }
    if (source == YAW_BENCH_DEBUG)
    {
        input->target_deg = yaw_bench_debug.target_deg;
        input->enabled = true;
    }
    return source;
}

/* 2026-11-28 仅对调试的辅助轨迹差分求角加速度，再乘等效惯量得到前馈力矩。 */
static float yaw_debug_inertia_torque(TrajectoryLimiter *profile)
{
    const float previous_rate = trajectory_limiter_current_velocity(profile);
    if (!isfinite(trajectory_limiter_update(profile, YAW_CONTROL_PERIOD_S)))
    {
        return 0.0f;
    }
    const float delta_rate = trajectory_limiter_current_velocity(profile) - previous_rate;
    const float accel      = clamp_float(delta_rate / YAW_CONTROL_PERIOD_S, -YAW_DEBUG_FF_ACCEL_RAD_S2, YAW_DEBUG_FF_ACCEL_RAD_S2);
    return YAW_DEBUG_INERTIA_KG_M2 * accel;
}

/* 2026-12-06 更新试车的惯量前馈和力矩限幅。 */
static void yaw_bench_output_update(float *torque, float *limit_nm)
{
    yaw_bench_torque_ff_nm = 0.0f;
    if (yaw_bench_mode != YAW_BENCH_DEBUG)
    {
        return;
    }
    if (yaw_bench_debug.inertia_ff_enabled)
    {
        yaw_bench_torque_ff_nm = yaw_debug_inertia_torque(&yaw_bench_debug.inertia_profile);
        *torque += yaw_bench_torque_ff_nm;
    }
    const float debug_limit_nm = yaw_bench_debug.follow_step_deg != 0.0f ?
                                 YAW_DEBUG_FOLLOW_LIMIT_NM : YAW_DEBUG_TORQUE_LIMIT_NM;
    *limit_nm = fminf(*limit_nm, debug_limit_nm);
}
