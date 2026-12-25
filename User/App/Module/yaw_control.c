#include "yaw_control.h"
#include "config.h"

#include <math.h>
#include "clamp.h"

#define YAW_RELOCK_RETRY_MS 20U
#define YAW_BREAKAWAY_FULL_REQUEST_RAD_S 0.075f
#define YAW_BREAKAWAY_STILL_RAD_S 0.015f
#define YAW_BREAKAWAY_EXIT_RAD_S 0.060f

YawControl yaw_control;

/* 2026-12-19 清空速度环陷波历史，避免失能、切换模式或重新使能带入旧瞬态。 */
static void yaw_rate_notch_reset(YawRateNotch *notch)
{
    notch->x1 = 0.0f;
    notch->x2 = 0.0f;
    notch->y1 = 0.0f;
    notch->y2 = 0.0f;
}

/* 2026-12-19 按预畸变双线性变换计算二阶陷波系数：f0=10.5 Hz、深度 -12 dB、Q=5、fs=1 kHz。 */
static void yaw_rate_notch_config(YawRateNotch *notch)
{
    const float k = tanf(PI * YAW_RATE_NOTCH_FREQ_HZ / YAW_RATE_NOTCH_SAMPLE_HZ);
    const float k2 = k * k;
    const float pole_zeta = 1.0f / (2.0f * YAW_RATE_NOTCH_Q);
    const float zero_zeta = pole_zeta * powf(10.0f, YAW_RATE_NOTCH_DEPTH_DB / 20.0f);
    const float a0 = 1.0f + 2.0f * pole_zeta * k + k2;
    *notch = (YawRateNotch) {
        .enabled = YAW_RATE_NOTCH_ENABLE != 0U,
        .b0 = (1.0f + 2.0f * zero_zeta * k + k2) / a0,
        .b1 = 2.0f * (k2 - 1.0f) / a0,
        .b2 = (1.0f - 2.0f * zero_zeta * k + k2) / a0,
        .a1 = 2.0f * (k2 - 1.0f) / a0,
        .a2 = (1.0f - 2.0f * pole_zeta * k + k2) / a0,
    };
}

/* 2026-12-19 单拍陷波更新；关闭时直通并清历史。 */
static float yaw_rate_notch_update(YawRateNotch *notch, float input)
{
    if (!notch->enabled)
    {
        yaw_rate_notch_reset(notch);
        return input;
    }
    const float output = notch->b0 * input + notch->b1 * notch->x1 + notch->b2 * notch->x2
                         - notch->a1 * notch->y1 - notch->a2 * notch->y2;
    notch->x2 = notch->x1;
    notch->x1 = input;
    notch->y2 = notch->y1;
    notch->y1 = output;
    return output;
}

/* 2026-12-11 初始化下板 Yaw 比例、积分、微分（PID）双环，沿用上板初值。 */
void yaw_control_init(void)
{
    yaw_control = (YawControl) {
        .feedforward = {
            .vision_rate_gain = 1.0f,
            .inertia_kg_m2 = YAW_INERTIA_FF_DEFAULT_KG_M2,
            .breakaway_pos_nm = YAW_BREAKAWAY_POSITIVE_NM,
            .breakaway_neg_nm = YAW_BREAKAWAY_NEGATIVE_NM,
            .breakaway_full_rate_rad_s = YAW_BREAKAWAY_FULL_REQUEST_RAD_S,
            .gyro_damp_gain = 0.15f,
        },
    };
    yaw_rate_notch_config(&yaw_control.rate_notch);
    pid_init_with_param(&yaw_control.manual.angle, PID_POSITION, &yaw_pid_defaults.manual.angle);
    pid_init_with_param(&yaw_control.manual.rate, PID_POSITION, &yaw_pid_defaults.manual.rate);
    pid_init_with_param(&yaw_control.vision.angle, PID_POSITION, &yaw_pid_defaults.vision.angle);
    pid_init_with_param(&yaw_control.vision.rate, PID_POSITION, &yaw_pid_defaults.vision.rate);
}

/* 2026-12-11 每 1 ms 用上板惯性测量单元（IMU）反馈和目标轨迹计算 Yaw 力矩。 */
float yaw_control_update(const YawInput *input, bool enabled, YawInputState state)
{
    yaw_control.status.input_online = state.online;
    const bool active               = enabled && state.enabled;
    if (yaw_control.status.active && (!active || yaw_control.status.vision != input->vision))
    {
        pid_clear(&yaw_control.manual.angle);
        pid_clear(&yaw_control.manual.rate);
        pid_clear(&yaw_control.vision.angle);
        pid_clear(&yaw_control.vision.rate);
        yaw_rate_notch_reset(&yaw_control.rate_notch);
    }
    yaw_control.status.active = active;
    yaw_control.status.vision = input->vision;

    yaw_control.target.angle_deg = input->target_deg;
    yaw_control.target.rate_rad_s = 0.0f;
    yaw_control.target.reference_rate_rad_s = 0.0f;
    yaw_control.target.correction_rate_rad_s = 0.0f;
    yaw_control.measure.angle_deg = input->angle_deg;
    yaw_control.measure.rate_rad_s = input->gyro_rad_s;
    yaw_control.target.error_deg = remainderf(input->target_deg - input->angle_deg, 360.0f);
    yaw_control.output.torque_nm = 0.0f;
    yaw_control.output.pid_nm = 0.0f;
    yaw_control.output.accel_ff_nm = 0.0f;
    yaw_control.output.breakaway_nm = 0.0f;
    if (!active)
    {
        yaw_rate_notch_reset(&yaw_control.rate_notch);
        return 0.0f;
    }

    YawPidLoops *loops = input->vision ? &yaw_control.vision : &yaw_control.manual;
    float speed = pid_calculate(&loops->angle, yaw_control.target.error_deg, 0.0f);
    if (!input->vision)
    {
        speed = clamp_float(speed, -YAW_MANUAL_CORRECTION_MAX_RAD_S, YAW_MANUAL_CORRECTION_MAX_RAD_S);
    }
    yaw_control.target.correction_rate_rad_s = speed;
    const bool feedforward_available         = state.feedforward_available;
    if (feedforward_available)
    {
        const float limit_rad_s = loops->angle.param.limit_output;
        const float rate_gain = input->vision ? yaw_control.feedforward.vision_rate_gain : 1.0f;
        /* 2026-12-25 视觉速度阻尼直接乘陀螺测量值（Derivative-on-Measurement），不对目标误差差分，
         * 避免上位机 100 Hz 阶梯目标在每 10 ms 更新时打出单拍 kd 尖峰。 */
        const float gyro_damp = input->vision && isfinite(input->gyro_rad_s) ?
            yaw_control.feedforward.gyro_damp_gain * input->gyro_rad_s : 0.0f;
        yaw_control.target.reference_rate_rad_s = rate_gain * input->target_rate_rad_s;
        speed = clamp_float(speed - gyro_damp + yaw_control.target.reference_rate_rad_s, -limit_rad_s, limit_rad_s);
        yaw_control.output.accel_ff_nm = yaw_control.feedforward.inertia_kg_m2 * input->target_accel_rad_s2;
    }
    yaw_control.target.rate_rad_s = speed;
    float torque = pid_calculate(&loops->rate, speed, yaw_control.measure.rate_rad_s);
    torque = yaw_rate_notch_update(&yaw_control.rate_notch, torque);
    yaw_control.output.pid_nm = torque;
    /* 2026-12-25 库仑摩擦在全部运动速度下都存在，旧逻辑在关节速度 0.06 rad/s 以上撤掉补偿，
     * 导致纯 P 速度环留下约 0.12 rad/s 的稳态掉速与换向死区。现按速度目标方向全程补偿，
     * 仅在换向减速（关节仍反向运动）时淡出，避免与摩擦助刹抢力矩；补偿不再受陷波输出符号门控。 */
    if (feedforward_available && isfinite(input->joint_rate_rad_s) && speed != 0.0f)
    {
        const float full_rate = (isfinite(yaw_control.feedforward.breakaway_full_rate_rad_s) &&
                                 yaw_control.feedforward.breakaway_full_rate_rad_s > 0.001f) ?
            yaw_control.feedforward.breakaway_full_rate_rad_s : YAW_BREAKAWAY_FULL_REQUEST_RAD_S;
        const float request = clamp_float(fabsf(speed) / full_rate, 0.0f, 1.0f);
        float assist_brake_fade = 1.0f;
        if (input->joint_rate_rad_s * speed < 0.0f)
        {
            assist_brake_fade = clamp_float(1.0f - fabsf(input->joint_rate_rad_s) / YAW_BREAKAWAY_EXIT_RAD_S, 0.0f, 1.0f);
        }
        const float coulomb_nm = speed > 0.0f ? yaw_control.feedforward.breakaway_pos_nm :
                                                yaw_control.feedforward.breakaway_neg_nm;
        yaw_control.output.breakaway_nm = request * assist_brake_fade * coulomb_nm;
    }
    const float limit_nm = loops->rate.param.limit_output;
    yaw_control.output.torque_nm = clamp_float(torque + yaw_control.output.accel_ff_nm + yaw_control.output.breakaway_nm,
                                              -limit_nm, limit_nm);
    return yaw_control.output.torque_nm;
}

/* 2026-12-04 驱动重连后请求上板锁定实测航向，收到确认后恢复输出。 */
uint8_t yaw_relock_state_update(YawRelock *relock, const YawInput *input, bool motor_ready,
                                bool remote_active, bool input_online, uint32_t now)
{
    if (!motor_ready)
    {
        relock->pending = relock->motor_seen;
        relock->requested = false;
        return 0U;
    }
    relock->motor_seen = true;
    if (!relock->pending || !remote_active || !input_online)
    {
        return 0U;
    }
    if (!relock->requested)
    {
        do
        {
            ++relock->sequence;
        } while (relock->sequence == 0U || relock->sequence == input->relock_ack);
        relock->requested = true;
        relock->last_request_ms = now - YAW_RELOCK_RETRY_MS;
    }
    if (!input->imu_stale && input->relock_hold && input->relock_ack == relock->sequence)
    {
        relock->pending = false;
    }
    else if ((uint32_t)(now - relock->last_request_ms) >= YAW_RELOCK_RETRY_MS)
    {
        relock->last_request_ms = now;
        return relock->sequence;
    }
    return 0U;
}
