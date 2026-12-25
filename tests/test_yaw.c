#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "yaw_control.h"
#include "yaw_bench_types.h"
#include "config.h"
#include "clamp.h"
#include "remote_control.h"
#include "yaw_bench_control.inc"

/* 2026-12-14 每个旧试车用例从关闭且无请求的状态起步。 */
static void test_yaw_bench_reset(void)
{
    yaw_bench_debug = (YawDebugControl) { 0 };
    yaw_bench_mode = YAW_BENCH_OFF;
    yaw_debug_request = 0U;
    yaw_control_init();
    yaw_control.rate_notch.enabled = false; /* 试车用例只验证原有逻辑，陷波由独立用例覆盖。 */
}

/* 2026-12-14 试车只在主机上叠加旧的阶跃前馈，并检查单独的试验限幅。 */
static float test_yaw_bench_update(const YawInput *input, bool enabled, uint32_t now_ms)
{
    YawInput sample = *input;
    sample.joint_rate_rad_s = NAN;
    float torque = yaw_control_update(&sample, enabled, yaw_input_state_select(&sample, now_ms));
    if (!yaw_control.status.active)
    {
        return 0.0f;
    }
    float limit = yaw_control.manual.rate.param.limit_output;
    yaw_bench_output_update(&torque, &limit);
    return clamp_float(torque, -limit, limit);
}

/* 2026-11-27 验证调试试验的角度回绕、时限、反馈丢失与行程边界。 */
static void test_debug_limits(void)
{
    test_yaw_bench_reset();
    const YawInput input = { .angle_deg = -175.0f };
    const uint32_t start = UINT32_MAX - 100U;
    yaw_debug_request = YAW_DEBUG_REQUEST_NEGATIVE;
    assert(yaw_control_mode_select(&input, false, true, true, false, 0.0f, start) == YAW_BENCH_DEBUG);
    assert(yaw_bench_debug.target_deg == 175.0f && yaw_debug_request == 0U);
    assert(yaw_control_mode_select(&input, false, true, true, false, 0.0f, start + 999U) == YAW_BENCH_DEBUG);
    assert(yaw_control_mode_select(&input, false, true, true, false, 0.0f, start + 1000U) == YAW_BENCH_OFF);
    assert(yaw_bench_debug.status == YAW_DEBUG_FINISHED);

    yaw_debug_request = YAW_DEBUG_REQUEST_POSITIVE;
    assert(yaw_control_mode_select(&input, false, true, true, false, 0.4f, 1000U) == YAW_BENCH_OFF);
    assert(yaw_bench_debug.status == YAW_DEBUG_REJECTED);
    yaw_debug_request = YAW_DEBUG_REQUEST_POSITIVE;
    assert(yaw_control_mode_select(&input, false, true, true, false, 0.0f, 1001U) == YAW_BENCH_DEBUG);
    assert(yaw_control_mode_select(&input, false, true, true, false, 0.61f, 1002U) == YAW_BENCH_OFF);
    assert(yaw_bench_debug.status == YAW_DEBUG_STOPPED);

    yaw_debug_request = YAW_DEBUG_REQUEST_POSITIVE;
    assert(yaw_control_mode_select(&input, false, true, true, false, 0.0f, 1003U) == YAW_BENCH_DEBUG);
    assert(yaw_control_mode_select(&input, false, true, false, false, 0.0f, 1004U) == YAW_BENCH_OFF);
    assert(yaw_bench_debug.status == YAW_DEBUG_STOPPED);
}

/* 2026-11-28 验证调试惯量前馈在加速和制动时反号，叠加后仍受总力矩限幅。 */
static void test_debug_inertia_feedforward(void)
{
    const uint32_t requests[] = { YAW_DEBUG_REQUEST_POSITIVE_FF, YAW_DEBUG_REQUEST_NEGATIVE_FF };
    for (unsigned i = 0; i < 2U; ++i)
    {
        const float direction = i == 0U ? 1.0f : -1.0f;
        test_yaw_bench_reset();
        YawInput input = { .angle_deg = 175.0f, .enabled = true, .received = true, .last_update_ms = 100U };
        yaw_debug_request = requests[i];
        yaw_bench_mode = yaw_control_mode_select(&input, false, true, true, false, 0.0f, 100U);
        assert(yaw_bench_mode == YAW_BENCH_DEBUG && yaw_bench_debug.inertia_ff_enabled);
        input.target_deg = yaw_bench_debug.target_deg;
        assert(fabsf(remainderf(input.target_deg - input.angle_deg, 360.0f) - 10.0f * direction) < 0.001f);
        assert(fabsf(test_yaw_bench_update(&input, true, 100U)) <= 1.0f);
        assert(fabsf(yaw_bench_torque_ff_nm - direction * 0.426f) < 1e-5f);

        for (uint32_t now = 101U; now <= 470U; ++now)
        {
            input.last_update_ms = now;
            const float output = test_yaw_bench_update(&input, true, now);
            assert(fabsf(output) <= 1.0f);
            assert(fabsf(yaw_bench_torque_ff_nm) <= 0.426f + 1e-5f);
            if (now == 290U)
            {
                assert(yaw_bench_torque_ff_nm * direction < -0.4f);
            }
        }
        assert(yaw_bench_torque_ff_nm == 0.0f);
        assert(test_yaw_bench_update(&input, false, 471U) == 0.0f);

        yaw_bench_mode = YAW_BENCH_OFF;
        yaw_bench_debug.status = YAW_DEBUG_FINISHED;
        yaw_debug_request = YAW_DEBUG_REQUEST_POSITIVE;
        yaw_bench_mode = yaw_control_mode_select(&input, false, true, true, false, 0.0f, 472U);
        assert(yaw_bench_mode == YAW_BENCH_DEBUG && !yaw_bench_debug.inertia_ff_enabled);
        input.target_deg = yaw_bench_debug.target_deg;
        assert(test_yaw_bench_update(&input, true, 472U) > 0.0f && yaw_bench_torque_ff_nm == 0.0f);
    }
}

/* 2026-11-28 验证车头跟随试验的档位门控、双向目标斜坡和退出。 */
static void test_debug_follow(void)
{
    YawInput input = { .angle_deg = 175.0f };
    test_yaw_bench_reset();
    yaw_debug_request = YAW_DEBUG_REQUEST_POSITIVE_FOLLOW;
    assert(yaw_control_mode_select(&input, true, false, true, true, 0.0f, 100U) == YAW_BENCH_REMOTE);
    assert(yaw_bench_debug.status == YAW_DEBUG_REJECTED);
    yaw_debug_request = YAW_DEBUG_REQUEST_POSITIVE_FOLLOW;
    assert(yaw_control_mode_select(&input, false, true, true, false, 0.0f, 100U) == YAW_BENCH_OFF);
    assert(yaw_bench_debug.status == YAW_DEBUG_REJECTED);

    yaw_debug_request = YAW_DEBUG_REQUEST_POSITIVE_FOLLOW;
    assert(yaw_control_mode_select(&input, false, true, true, true, 0.0f, 100U) == YAW_BENCH_DEBUG);
    assert(yaw_bench_debug.target_deg == 175.0f && yaw_debug_request == 0U);
    assert(yaw_control_mode_select(&input, false, true, true, true, 0.0f, 225U) == YAW_BENCH_DEBUG);
    assert(yaw_bench_debug.target_deg == -177.5f);
    assert(yaw_control_mode_select(&input, false, true, true, true, 0.0f, 8349U) == YAW_BENCH_DEBUG);
    assert(yaw_bench_debug.target_deg == -170.0f);
    assert(yaw_control_mode_select(&input, false, true, true, true, 0.0f, 8350U) == YAW_BENCH_OFF);
    assert(yaw_bench_debug.status == YAW_DEBUG_FINISHED);

    yaw_debug_request = YAW_DEBUG_REQUEST_NEGATIVE_FOLLOW;
    assert(yaw_control_mode_select(&input, false, true, true, true, 0.0f, 9000U) == YAW_BENCH_DEBUG);
    assert(yaw_control_mode_select(&input, false, true, true, true, 0.0f, 9250U) == YAW_BENCH_DEBUG);
    assert(yaw_bench_debug.target_deg == 160.0f);
    assert(yaw_control_mode_select(&input, false, false, true, true, 0.0f, 9251U) == YAW_BENCH_OFF);
    assert(yaw_bench_debug.status == YAW_DEBUG_STOPPED);
}

/* 2026-11-28 验证大行程联动的斜坡速度、保持时长和行程门控。 */
static void test_debug_follow_wide(void)
{
    YawInput input = { .angle_deg = 175.0f };
    test_yaw_bench_reset();
    yaw_debug_request = YAW_DEBUG_REQUEST_POSITIVE_FOLLOW_WIDE;
    assert(yaw_control_mode_select(&input, false, true, true, true, 0.0f, 100U) == YAW_BENCH_DEBUG);
    assert(yaw_control_mode_select(&input, false, true, true, true, 0.0f, 350U) == YAW_BENCH_DEBUG);
    assert(yaw_bench_debug.target_deg == -170.0f);
    assert(yaw_control_mode_select(&input, false, true, true, true, 0.0f, 8849U) == YAW_BENCH_DEBUG);
    assert(yaw_bench_debug.target_deg == -140.0f);
    assert(yaw_control_mode_select(&input, false, true, true, true, 0.0f, 8850U) == YAW_BENCH_OFF);
    assert(yaw_bench_debug.status == YAW_DEBUG_FINISHED);

    yaw_debug_request = YAW_DEBUG_REQUEST_NEGATIVE_FOLLOW_WIDE;
    assert(yaw_control_mode_select(&input, false, true, true, true, 0.0f, 9000U) == YAW_BENCH_DEBUG);
    assert(yaw_control_mode_select(&input, false, true, true, true, 0.0f, 9750U) == YAW_BENCH_DEBUG);
    assert(yaw_bench_debug.target_deg == 130.0f);
    assert(yaw_control_mode_select(&input, false, true, true, true, -0.60f, 9751U) == YAW_BENCH_OFF);
    assert(yaw_bench_debug.status == YAW_DEBUG_STOPPED);
}

/* 2026-11-28 验证手动角速度前馈、松杆制动及模式隔离。 */
static void test_manual_speed_feedforward(void)
{
    yaw_control_init();
    yaw_control.rate_notch.enabled = false;
    yaw_control.feedforward.breakaway_pos_nm = 0.0f;
    yaw_control.feedforward.breakaway_neg_nm = 0.0f; /* 纯速度前馈核对关闭摩擦补偿。 */
    /* 用固定速度环参数验证纯比例和限幅，实车调参由 config.c 提供。 */
    yaw_control.manual.rate.param.ki = 0.0f;
    yaw_control.manual.rate.param.limit_output = 2.0f;
    YawInput input = { .target_rate_rad_s = 0.5f, .joint_rate_rad_s = 0.1f, .enabled = true, .received = true, .last_update_ms = 100U };
    const float expected = 0.5f * yaw_control.manual.rate.param.kp;
    assert(fabsf(yaw_control_update(&input, true, yaw_input_state_select(&input, 100U)) - expected) < 0.0001f);
    input.target_rate_rad_s = -0.5f;
    assert(fabsf(yaw_control_update(&input, true, yaw_input_state_select(&input, 101U)) + expected) < 0.0001f);

    input.target_rate_rad_s = 0.0f;
    input.gyro_rad_s = 0.5f;
    assert(fabsf(yaw_control_update(&input, true, yaw_input_state_select(&input, 102U)) + expected) < 0.0001f);

    input.gyro_rad_s = 0.0f;
    input.target_rate_rad_s = 4.0f;
    assert(yaw_control_update(&input, true, yaw_input_state_select(&input, 103U)) == yaw_control.manual.rate.param.limit_output);
    yaw_control.manual.angle.param.limit_output = 0.5f;
    assert(fabsf(yaw_control_update(&input, true, yaw_input_state_select(&input, 104U)) - expected) < 0.0001f);
    input.imu_stale = true;
    assert(yaw_control_update(&input, true, yaw_input_state_select(&input, 105U)) == 0.0f);
    input.imu_stale = false;
    input.vision = true;
    input.target_rate_rad_s = 0.0f;
    assert(yaw_control_update(&input, true, yaw_input_state_select(&input, 106U)) == 0.0f);
    input.vision = false;
    input.target_rate_rad_s = 4.0f;
    input.relock_hold = true;
    assert(yaw_control_update(&input, true, yaw_input_state_select(&input, 107U)) == 0.0f);
}

/* 2026-12-19 验证速度环 10.5 Hz 二阶陷波：10.5 Hz 衰减约 -12 dB，1.5 Hz 通带增益≈1 且附加相位 <3°。 */
static void test_rate_notch(void)
{
    const float freqs[2] = { 1.5f, 10.5f };
    for (unsigned index = 0U; index < 2U; ++index)
    {
        yaw_control_init();
        /* 只保留速度环比例通道：角度环置零，手动速度参考直通速度环，关闭起步补偿。 */
        yaw_control.manual.angle.param.kp = 0.0f;
        yaw_control.manual.angle.param.ki = 0.0f;
        yaw_control.manual.angle.param.kd = 0.0f;
        yaw_control.manual.rate.param.kp = 1.0f;
        yaw_control.manual.rate.param.ki = 0.0f;
        yaw_control.manual.rate.param.kd = 0.0f;
        yaw_control.manual.rate.param.limit_output = 3.0f;
        assert(yaw_control.rate_notch.enabled);
        YawInput input = { .enabled = true, .received = true, .joint_rate_rad_s = NAN };
        float sum_sin = 0.0f;
        float sum_cos = 0.0f;
        const float omega = 2.0f * 3.14159265358979323846f * freqs[index] / 1000.0f;
        const unsigned settle = 3000U;
        const unsigned measure = 3000U;
        for (unsigned n = 0U; n < settle + measure; ++n)
        {
            const uint32_t now = 100U + n;
            input.last_update_ms = now;
            input.target_rate_rad_s = sinf(omega * (float) n);
            const float torque = yaw_control_update(&input, true, yaw_input_state_select(&input, now));
            if (n >= settle)
            {
                sum_sin += torque * sinf(omega * (float) n);
                sum_cos += torque * cosf(omega * (float) n);
            }
        }
        const float projection_sin = 2.0f * sum_sin / (float) measure;
        const float projection_cos = 2.0f * sum_cos / (float) measure;
        const float gain = sqrtf(projection_sin * projection_sin + projection_cos * projection_cos);
        const float phase_deg = atan2f(projection_cos, projection_sin) * 180.0f / 3.14159265358979323846f;
        if (index == 0U)
        {
            assert(fabsf(gain - 1.0f) < 0.01f);
            assert(fabsf(phase_deg) < 3.0f);
        }
        else
        {
            assert(fabsf(gain - 0.251f) < 0.02f); /* -12 dB 陷波中心增益。 */
        }
        yaw_control_update(&input, false, yaw_input_state_select(&input, 6100U));
    }
}

/* 2026-11-21 验证 Yaw 双环回绕、阻尼、限幅、失能清积分和反馈超时。 */
/* 2026-12-25 验证库仑/起步摩擦补偿在静止起步与同向运动中全额叠加，反向换向减速时淡出。 */
static void test_coulomb_friction_feedforward(void)
{
    yaw_control_init();
    yaw_control.rate_notch.enabled = false;
    yaw_control.manual.angle.param.kp = 0.0f;
    yaw_control.manual.angle.param.ki = 0.0f;
    yaw_control.manual.rate.param.kp = 1.0f;
    yaw_control.manual.rate.param.ki = 0.0f;
    yaw_control.manual.rate.param.limit_output = 3.0f;
    YawInput input = { .enabled = true, .received = true, .last_update_ms = 100U, .joint_rate_rad_s = 0.0f };

    /* 正向满速参考（0.5 rad/s）：速度环 PID 力矩 + 正向摩擦补偿 0.173 N·m。 */
    input.target_rate_rad_s = 0.5f;
    float torque = yaw_control_update(&input, true, yaw_input_state_select(&input, 100U));
    assert(yaw_control.output.breakaway_nm > 0.16f && yaw_control.output.breakaway_nm < 0.18f);
    assert(fabsf(torque - (yaw_control.output.pid_nm + yaw_control.output.breakaway_nm)) < 0.0001f);

    /* 运动中（关节速度 0.5 rad/s，高于旧逻辑 0.06 退出阈值）摩擦补偿依然保留。 */
    input.joint_rate_rad_s = 0.5f;
    torque = yaw_control_update(&input, true, yaw_input_state_select(&input, 101U));
    assert(fabsf(yaw_control.output.breakaway_nm - 0.173f) < 0.0001f);
    assert(fabsf(torque - (yaw_control.output.pid_nm + 0.173f)) < 0.0001f);

    /* 反向目标在静止时补偿 -0.134 N·m。 */
    input.target_rate_rad_s = -0.5f;
    input.joint_rate_rad_s = 0.0f;
    yaw_control_update(&input, true, yaw_input_state_select(&input, 102U));
    assert(fabsf(yaw_control.output.breakaway_nm + 0.134f) < 0.0001f);

    /* 换向减速（关节仍正向 0.5 rad/s 但目标反向）时摩擦助刹，不叠加反向补偿。 */
    input.joint_rate_rad_s = 0.5f;
    yaw_control_update(&input, true, yaw_input_state_select(&input, 103U));
    assert(yaw_control.output.breakaway_nm == 0.0f);

    /* 零目标速度不产生摩擦抖动。 */
    input.target_rate_rad_s = 0.0f;
    input.joint_rate_rad_s = 0.0f;
    yaw_control_update(&input, true, yaw_input_state_select(&input, 104U));
    assert(yaw_control.output.breakaway_nm == 0.0f);
}

/* 2026-12-25 验证视觉速度阻尼直接作用在陀螺测量值上（DOM）：100 Hz 阶梯目标跳变不产生 kd 微分尖峰。 */
static void test_gyro_damping_on_measurement(void)
{
    yaw_control_init();
    yaw_control.rate_notch.enabled = false;
    yaw_control.feedforward.breakaway_pos_nm = 0.0f;
    yaw_control.feedforward.breakaway_neg_nm = 0.0f;
    assert(yaw_control.vision.angle.param.kd == 0.0f); /* PID 内部误差微分必须为 0。 */
    assert(fabsf(yaw_control.feedforward.gyro_damp_gain - 0.15f) < 0.0001f);

    YawInput input = {
        .enabled = true, .vision = true, .received = true, .last_update_ms = 100U,
        .target_deg = 10.0f, .angle_deg = 0.0f, .gyro_rad_s = 0.0f, .joint_rate_rad_s = NAN,
    };
    yaw_control_update(&input, true, yaw_input_state_select(&input, 100U));
    const float rate_before_step = yaw_control.target.rate_rad_s;

    /* 下一拍目标角阶梯跳变 +2°，陀螺未动：速度环目标只按外环 Kp 线性变化，无 kd 尖峰。 */
    input.target_deg = 12.0f;
    yaw_control_update(&input, true, yaw_input_state_select(&input, 101U));
    const float expected_step = yaw_control.vision.angle.param.kp * 2.0f;
    assert(fabsf((yaw_control.target.rate_rad_s - rate_before_step) - expected_step) < 0.001f);

    /* 目标不动、陀螺以 +0.5 rad/s 转动：陀螺阻尼从速度目标中减去 gyro_damp_gain * gyro。 */
    input.target_deg = 10.0f;
    yaw_control_update(&input, true, yaw_input_state_select(&input, 102U));
    const float rate_at_rest = yaw_control.target.rate_rad_s;
    input.gyro_rad_s = 0.5f;
    yaw_control_update(&input, true, yaw_input_state_select(&input, 103U));
    assert(fabsf(yaw_control.target.rate_rad_s - (rate_at_rest - 0.15f * 0.5f)) < 0.001f);
}

int main(void)
{
    test_rate_notch();
    test_gyro_damping_on_measurement();
    test_coulomb_friction_feedforward();
    test_debug_limits();
    test_debug_inertia_feedforward();
    test_debug_follow();
    test_debug_follow_wide();
    test_manual_speed_feedforward();
    yaw_control_init();
    yaw_control.rate_notch.enabled = false;
    yaw_control.feedforward.breakaway_pos_nm = 0.0f;
    yaw_control.feedforward.breakaway_neg_nm = 0.0f;
    yaw_control.feedforward.gyro_damp_gain = 0.0f;
    /* 固定测试用积分增益和限幅，实车默认值可独立调节。 */
    yaw_control.manual.angle.param.ki = 0.001f;
    yaw_control.manual.angle.param.limit_integral = 100.0f;
    yaw_control.manual.rate.param.limit_integral = 1.2f;
    yaw_control.manual.rate.param.limit_output = 3.0f;
    YawInput input = { .target_deg = -179.0f, .angle_deg = 179.0f,
                       .joint_rate_rad_s = 0.1f,
                       .enabled = true, .received = true, .last_update_ms = 100U };
    float torque = yaw_control_update(&input, true, yaw_input_state_select(&input, 100U));
    assert(fabsf(yaw_control.target.error_deg - 2.0f) < 0.001f);
    assert(fabsf(yaw_control.manual.angle.iout - 0.002f) < 0.00001f);
    assert(torque > 0.0f && torque <= 3.0f);
    input.gyro_rad_s = 3.0f;
    assert(yaw_control_update(&input, true, yaw_input_state_select(&input, 101U)) < 0.0f);
    input.target_deg = 100.0f;
    input.angle_deg = 0.0f;
    input.gyro_rad_s = 0.0f;
    yaw_control.manual.rate.param.kp = 2.0f; /* 确保限幅测试覆盖手动外环限速后的饱和。 */
    yaw_control.manual.rate.param.ki = 0.1f; /* 临时启用积分，验证失能时会清除。 */
    assert(yaw_control_update(&input, true, yaw_input_state_select(&input, 102U)) == 3.0f);
    assert(fabsf(yaw_control.manual.angle.iout - 0.1f) < 0.00001f);
    assert(yaw_control.manual.rate.integral != 0.0f);
    assert(yaw_control_update(&input, false, yaw_input_state_select(&input, 103U)) == 0.0f);
    assert(yaw_control.manual.angle.iout == 0.0f);
    assert(yaw_control.manual.rate.integral == 0.0f && !yaw_control.status.active);
    assert(yaw_control_update(&input, true, yaw_input_state_select(&input, 149U)) > 0.0f);
    assert(yaw_control_update(&input, true, yaw_input_state_select(&input, 150U)) == 0.0f && !yaw_control.status.input_online);
    input.last_update_ms = UINT32_MAX - 20U;
    assert(yaw_control_update(&input, true, yaw_input_state_select(&input, 28U)) > 0.0f);
    assert(yaw_control_update(&input, true, yaw_input_state_select(&input, 29U)) == 0.0f);
    input.last_update_ms = 30U;
    input.enabled = false;
    assert(yaw_control_update(&input, true, yaw_input_state_select(&input, 30U)) == 0.0f);
    input.enabled = true;
    input.target_deg = input.angle_deg = 0.0f;
    input.gyro_rad_s = 1.0f;
    assert(yaw_control_update(&input, true, yaw_input_state_select(&input, 30U)) < 0.0f);
    input.vision = true;
    assert(yaw_control_update(&input, true, yaw_input_state_select(&input, 31U)) < 0.0f);
    assert(yaw_control.manual.rate.integral == 0.0f);
    assert(yaw_control.vision.rate.measure == 1.0f);
    /* 视觉目标跳动一档 CAN 量化步长时，力矩只由双环计算。 */
    input.gyro_rad_s = 0.0f;
    input.target_deg = 0.01f;
    torque = yaw_control_update(&input, true, yaw_input_state_select(&input, 32U));
    assert(fabsf(torque - yaw_control.output.pid_nm) < 0.0001f);
    input.target_deg = 0.0f;
    torque = yaw_control_update(&input, true, yaw_input_state_select(&input, 33U));
    assert(fabsf(torque - yaw_control.output.pid_nm) < 0.0001f);
    puts("Yaw: shortest angle, gyro damping, limits, mode reset and timeout passed");
}
