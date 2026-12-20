#include <assert.h>
#include <math.h>
#include "axis_identification.h"

int main(void)
{
    const float pi = 3.14159265f;
    const float amplitude = 0.07f;
    const AxisTrackingReference origin = axis_tracking_reference(amplitude, 0.0f, pi);
    assert(origin.angle_rad == 0.0f && origin.rate_rad_s == 0.0f && origin.accel_rad_s2 == 0.0f);
    const AxisTrackingReference right = axis_tracking_reference(amplitude, 0.5f * pi, pi);
    const AxisTrackingReference left = axis_tracking_reference(amplitude, 1.5f * pi, pi);
    assert(fabsf(right.angle_rad - amplitude) < 1e-6f && fabsf(left.angle_rad + amplitude) < 1e-6f);
    assert(fabsf(right.rate_rad_s) < 1e-6f && fabsf(left.rate_rad_s) < 1e-6f);
    assert(fabsf(right.accel_rad_s2 + 3.0f * amplitude * pi * pi) < 1e-5f);
    assert(fabsf(left.accel_rad_s2 - 3.0f * amplitude * pi * pi) < 1e-5f);
    const AxisTrackingReference end = axis_tracking_reference(amplitude, 4.0f * pi, pi);
    assert(fabsf(end.angle_rad) < 1e-6f && fabsf(end.rate_rad_s) < 1e-6f && fabsf(end.accel_rad_s2) < 1e-5f);

    const AxisIdentificationConfig config = {
        .excitation_nm = 0.2f, .torque_limit_nm = 1.0f, .start_position_rad = 0.35f,
        .travel_limit_rad = 0.6f, .start_rate_rad_s = 0.15f, .rate_limit_rad_s = 1.5f,
        .chip_ms = 1U, .sample_ms = 1U,
    };
    AxisIdentification trial = { 0 };
    AxisIdentificationSample samples[126];
    const uint32_t start = UINT32_MAX - 30U;
    float excitation;
    const AxisIdentificationConfig invalid = { 0 };
    assert(!axis_identification_state_update(&trial, &invalid, true, true, start, 0.0f, 0.0f, &excitation));
    assert(trial.status == AXIS_ID_INVALID_CONFIG);
    assert(!axis_identification_state_update(&trial, &config, false, true, start, 0.0f, 0.0f, &excitation));
    assert(!axis_identification_state_update(&trial, &config, true, false, start, 0.0f, 0.0f, &excitation));
    assert(trial.status == AXIS_ID_INPUT_UNAVAILABLE);
    assert(!axis_identification_state_update(&trial, &config, true, true, start + 1U, 0.0f, 0.0f, &excitation));
    assert(!axis_identification_state_update(&trial, &config, false, true, start, 0.0f, 0.0f, &excitation));

    unsigned rises = 0;
    for (uint32_t i = 0; i < 126U; ++i)
    {
        assert(axis_identification_state_update(&trial, &config, true, true, start + i, 0.0f, 0.0f, &excitation));
        assert(fabsf(excitation) == 0.2f);
        if (i >= 63U)
        {
            assert(excitation == -samples[i - 63U].excitation_nm);
        }
        else if (i && excitation > samples[i - 1U].excitation_nm)
        {
            ++rises;
        }
        const AxisIdentificationSample sample = { .time_ms = start + i, .excitation_nm = excitation };
        axis_identification_record(&trial, &config, samples, 126U, &sample);
        assert(trial.count == i + 1U);
    }
    assert(rises >= 14U);
    assert(!axis_identification_state_update(&trial, &config, true, true, start + 126U, 0.0f, 0.0f, &excitation));
    assert(trial.status == AXIS_ID_COMPLETE && trial.count == 126U && excitation == 0.0f);
    assert(!axis_identification_state_update(&trial, &config, false, true, 300U, 0.0f, 0.0f, &excitation));
    assert(!axis_identification_state_update(&trial, &config, true, true, 301U, 0.36f, 0.0f, &excitation));
    assert(trial.status == AXIS_ID_OUTSIDE_START);
    assert(!axis_identification_state_update(&trial, &config, false, true, 302U, 0.0f, 0.0f, &excitation));
    assert(axis_identification_state_update(&trial, &config, true, true, 303U, 0.0f, 0.0f, &excitation));
    assert(!axis_identification_state_update(&trial, &config, true, true, 304U, 0.61f, 0.0f, &excitation));
    assert(trial.status == AXIS_ID_TRAVEL_LIMIT && excitation == 0.0f);
    assert(!axis_identification_state_update(&trial, &config, false, true, 305U, 0.0f, 0.0f, &excitation));
    assert(axis_identification_state_update(&trial, &config, true, true, 306U, 0.0f, 0.0f, &excitation));
    assert(!axis_identification_state_update(&trial, &config, false, true, 307U, 0.0f, 0.0f, &excitation));
    assert(trial.status == AXIS_ID_STOPPED && excitation == 0.0f);

    for (int sign = -1; sign <= 1; sign += 2)
    {
        AxisBreakaway ramp = { 0 };
        AxisBreakawayResult result = { 0 };
        float command;
        assert(axis_breakaway_state_update(&ramp, &result, 100, sign, 0.002f, 0.0f, 0.0f, &command)
               == AXIS_ID_NOT_SETTLED && command == 0.0f);
        for (uint32_t elapsed = 0U; elapsed < 300U; ++elapsed)
        {
            const float gyro_noise_rad_s = elapsed % 2U == 0U ? 0.03f : -0.03f;
            assert(axis_breakaway_state_update(&ramp, &result, elapsed, sign, 0.0002f,
                                               gyro_noise_rad_s, 0.0f, &command)
                   == AXIS_ID_RUNNING && command == 0.0f);
        }
        assert(axis_breakaway_state_update(&ramp, &result, 3300, sign, 0.0f, 0.0f, 0.0f, &command)
               == AXIS_ID_RUNNING && fabsf(command - sign * 0.15f) < 1e-6f);
        assert(axis_breakaway_state_update(&ramp, &result, 3301, sign, sign * 0.002f, sign * 0.03f,
                                           sign * 0.14f, &command) == AXIS_ID_RUNNING);
        assert(axis_breakaway_state_update(&ramp, &result, 3320, sign, sign * 0.002f, sign * 0.03f,
                                           sign * 0.15f, &command) == AXIS_ID_RUNNING);
        assert(axis_breakaway_state_update(&ramp, &result, 3321, sign, sign * 0.003f, sign * 0.04f,
                                           sign * 0.16f, &command) == AXIS_ID_COMPLETE && command == 0.0f);
        assert(result.feedback_nm == sign * 0.14f);
        assert(axis_breakaway_state_update(&ramp, &result, 9300, sign, 0.0f, 0.0f, 0.0f, &command)
               == AXIS_ID_TORQUE_LIMIT && command == 0.0f);
    }

    for (int sign = -1; sign <= 1; sign += 2)
    {
        const AxisFrictionReference start = axis_friction_reference(0U, (float)sign);
        const AxisFrictionReference ramp = axis_friction_reference(250U, (float)sign);
        const AxisFrictionReference low = axis_friction_reference(1000U, (float)sign);
        const AxisFrictionReference transition = axis_friction_reference(2000U, (float)sign);
        const AxisFrictionReference high = axis_friction_reference(3000U, (float)sign);
        const AxisFrictionReference done = axis_friction_reference(AXIS_FRICTION_TOTAL_MS, (float)sign);
        assert(start.rate_rad_s == 0.0f && !start.record);
        assert(fabsf(ramp.rate_rad_s - sign * 0.0375f) < 1e-6f && !ramp.record);
        assert(fabsf(low.rate_rad_s - sign * 0.075f) < 1e-6f && low.record && low.plateau == 0U);
        assert(fabsf(transition.rate_rad_s - sign * 0.075f) < 1e-6f && !transition.record);
        assert(fabsf(high.rate_rad_s - sign * 0.125f) < 1e-6f && high.record && high.plateau == 1U);
        assert(done.rate_rad_s == 0.0f && !done.record);
        assert(axis_friction_plateau_valid(100U, 90U, low.rate_rad_s, low.rate_rad_s));
        assert(!axis_friction_plateau_valid(100U, 0U, 0.001f, low.rate_rad_s));
        assert(!axis_friction_plateau_valid(100U, 89U, low.rate_rad_s, low.rate_rad_s));
        assert(!axis_friction_plateau_valid(89U, 89U, low.rate_rad_s, low.rate_rad_s));
        assert(!axis_friction_plateau_valid(100U, 90U, -low.rate_rad_s, low.rate_rad_s));
    }

}
