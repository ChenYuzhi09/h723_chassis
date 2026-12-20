#include "axis_identification.h"

#include <math.h>

_Static_assert(sizeof(AxisIdentificationSample) == 32U, "Axis identification capture format changed");

/* 2026-12-11 生成 6 阶伪随机二进制序列，后半轮使用反码以抵消完整周期的直流分量。 */
static float axis_identification_excitation(uint32_t chip, float amplitude_nm)
{
    uint8_t state = 0x3FU;
    for (uint32_t i = 0U; i < chip % AXIS_IDENTIFICATION_HALF_CHIPS; ++i)
    {
        const uint8_t bit = (uint8_t) ((state ^ (state >> 1)) & 1U);
        state = (uint8_t) ((state >> 1) | (bit << 5));
    }
    const bool positive = ((state & 1U) != 0U) != (chip >= AXIS_IDENTIFICATION_HALF_CHIPS);
    return positive ? amplitude_nm : -amplitude_nm;
}

/* 2026-12-11 在明确启动后运行一轮轴辨识，按反馈、行程、速度和时序终止试验输出。 */
bool axis_identification_state_update(AxisIdentification *trial, const AxisIdentificationConfig *config,
                                      bool run, bool feedback_valid, uint32_t now, float position_rad,
                                      float rate_rad_s, float *excitation_nm)
{
    *excitation_nm = 0.0f;
    if (!run)
    {
        if (trial->status == AXIS_ID_RUNNING)
        {
            trial->status = AXIS_ID_STOPPED;
        }
        trial->request_seen = false;
        return false;
    }
    feedback_valid = feedback_valid && isfinite(position_rad) && isfinite(rate_rad_s);
    if (!trial->request_seen)
    {
        trial->request_seen = true;
        if (config->chip_ms == 0U || config->sample_ms == 0U ||
            !(config->excitation_nm > 0.0f && config->excitation_nm <= config->torque_limit_nm &&
              config->start_position_rad >= 0.0f && config->start_position_rad < config->travel_limit_rad &&
              config->start_rate_rad_s >= 0.0f && config->start_rate_rad_s < config->rate_limit_rad_s) ||
            !isfinite(config->torque_limit_nm) || !isfinite(config->travel_limit_rad) || !isfinite(config->rate_limit_rad_s))
        {
            trial->status = AXIS_ID_INVALID_CONFIG;
            return false;
        }
        if (!feedback_valid)
        {
            trial->status = AXIS_ID_INPUT_UNAVAILABLE;
            return false;
        }
        if (fabsf(position_rad) > config->start_position_rad || fabsf(rate_rad_s) > config->start_rate_rad_s)
        {
            trial->status = AXIS_ID_OUTSIDE_START;
            return false;
        }
        trial->count = 0U;
        trial->start_ms = now;
        trial->last_sample_ms = now - config->sample_ms;
        trial->last_tick_ms = now;
        trial->status = AXIS_ID_RUNNING;
    }
    if (trial->status != AXIS_ID_RUNNING)
    {
        return false;
    }
    const uint32_t chip = (uint32_t) (now - trial->start_ms) / config->chip_ms;
    if (!feedback_valid)
    {
        trial->status = AXIS_ID_INPUT_UNAVAILABLE;
    }
    else if (fabsf(position_rad) >= config->travel_limit_rad)
    {
        trial->status = AXIS_ID_TRAVEL_LIMIT;
    }
    else if (fabsf(rate_rad_s) >= config->rate_limit_rad_s)
    {
        trial->status = AXIS_ID_SPEED_LIMIT;
    }
    else if ((uint32_t) (now - trial->last_tick_ms) > config->sample_ms)
    {
        trial->status = AXIS_ID_TIMING_GAP;
    }
    else if (chip >= 2U * AXIS_IDENTIFICATION_HALF_CHIPS)
    {
        trial->status = AXIS_ID_COMPLETE;
    }
    else
    {
        trial->last_tick_ms = now;
        *excitation_nm = axis_identification_excitation(chip, config->excitation_nm);
        return true;
    }
    return false;
}

/* 2026-12-11 用三次正弦生成往复轨迹，整周期起止时位置、速度和加速度均为零。 */
AxisTrackingReference axis_tracking_reference(float amplitude_rad, float phase_rad, float angular_frequency_rad_s)
{
    const float sine = sinf(phase_rad);
    const float cosine = cosf(phase_rad);
    const float gain = 3.0f * amplitude_rad * angular_frequency_rad_s;
    return (AxisTrackingReference) {
        .angle_rad = amplitude_rad * sine * sine * sine,
        .rate_rad_s = gain * sine * sine * cosine,
        .accel_rad_s2 = gain * angular_frequency_rad_s * sine * (2.0f - 3.0f * sine * sine),
    };
}

/* 2026-12-11 按试验采样周期保存命令、反馈和两路接收时间。 */
void axis_identification_record(AxisIdentification *trial, const AxisIdentificationConfig *config,
                                AxisIdentificationSample *samples, uint32_t capacity,
                                const AxisIdentificationSample *sample)
{
    if (trial->status == AXIS_ID_RUNNING && trial->count < capacity &&
        (uint32_t) (sample->time_ms - trial->last_sample_ms) >= config->sample_ms)
    {
        samples[trial->count] = *sample;
        trial->last_sample_ms = sample->time_ms;
        ++trial->count;
    }
}

/* 2026-12-13 从静止缓升力矩，记录首次持续起转时的力矩。 */
AxisIdentificationStatus axis_breakaway_state_update(AxisBreakaway *state, AxisBreakawayResult *result,
                                                      uint32_t elapsed_ms, float move_sign, float position_rad,
                                                      float rate_rad_s, float feedback_nm, float *command_nm)
{
    *command_nm = 0.0f;
    const float displacement_rad = position_rad - state->start_position_rad;
    if (elapsed_ms < 300U)
    {
        /* 零力矩静止窗用编码器位移判断，避免 IMU 噪声打断起步。 */
        return fabsf(displacement_rad) >= 0.0015f ? AXIS_ID_NOT_SETTLED : AXIS_ID_RUNNING;
    }
    if (elapsed_ms >= 9300U)
    {
        return AXIS_ID_TORQUE_LIMIT;
    }
    const float ramp_nm = move_sign * 0.00005f * (float) (elapsed_ms - 300U);
    if (move_sign * displacement_rad < 0.0015f || move_sign * rate_rad_s < 0.02f)
    {
        state->motion_seen = false;
        *command_nm = ramp_nm;
        return AXIS_ID_RUNNING;
    }
    if (!state->motion_seen)
    {
        state->motion_seen = true;
        state->motion_since_ms = elapsed_ms;
        *result = (AxisBreakawayResult) {
            .command_nm = ramp_nm,
            .feedback_nm = feedback_nm,
            .displacement_rad = displacement_rad,
            .rate_rad_s = rate_rad_s,
        };
    }
    if (elapsed_ms - state->motion_since_ms >= 20U)
    {
        return AXIS_ID_COMPLETE;
    }
    *command_nm = result->command_nm;
    return AXIS_ID_RUNNING;
}

/* 2026-12-13 生成两档低速平台，限速切换段结束后再统计维持力矩。 */
AxisFrictionReference axis_friction_reference(uint32_t elapsed_ms, float direction)
{
    if (elapsed_ms >= AXIS_FRICTION_TOTAL_MS)
    {
        return (AxisFrictionReference) { 0 };
    }
    const uint32_t plateau = elapsed_ms / AXIS_FRICTION_PLATEAU_MS;
    const uint32_t phase_ms = elapsed_ms % AXIS_FRICTION_PLATEAU_MS;
    const float start_rate = plateau == 0U ? 0.0f : 0.075f;
    const float end_rate = plateau == 0U ? 0.075f : 0.125f;
    const float ramp = phase_ms < 500U ? (float)phase_ms / 500.0f : 1.0f;
    return (AxisFrictionReference) {
        .rate_rad_s = direction * (start_rate + (end_rate - start_rate) * ramp),
        .plateau = (uint8_t)plateau,
        .record = phase_ms >= 1000U,
    };
}

/* 2026-12-13 检查低速平台是否有足够的样本持续跟踪目标速度。 */
bool axis_friction_plateau_valid(uint32_t samples, uint32_t tracking_samples, float mean_rate_rad_s,
                                 float target_rate_rad_s)
{
    return samples >= 90U && tracking_samples >= samples - samples / 10U &&
           fabsf(mean_rate_rad_s - target_rate_rad_s) <= AXIS_FRICTION_RATE_TOLERANCE_RAD_S;
}
