/**
  ******************************************************************************
  * @file           : control_task.c
  * @brief          : Control task
  * @author         : GrassFan Wang
  * @date           : 2025/01/22
  * @version        : v2.1
  ******************************************************************************
  * @attention      : None
  ******************************************************************************
  */
/* USER CODE END Header */

#include "control_task.h"
#include "chassis.h"
#include "FreeRTOS.h"
#include "task.h"
#include "bsp_uart.h"
#include "can_task.h"
#include "remote_control.h"
#include "motor.h"
#include "bsp_tick.h"

volatile ControlDiagnostics control_diagnostics;

#if defined(H723_AXIS_IDENTIFICATION_BENCH)
#include <math.h>
#include "axis_identification.h"
#include "bsp_can.h"
#include "clamp.h"
#include "config.h"

#define YAW_IDENTIFICATION_SAMPLE_CAPACITY 1008U

#define YAW_IDENTIFICATION_CHIP_MS 80U
#define YAW_AB_PASS_MS (AXIS_IDENTIFICATION_HALF_CHIPS * YAW_IDENTIFICATION_CHIP_MS)
#define YAW_AB_HOLD_MS 500U
#define YAW_AB_TRACK_MS 4000U
#define YAW_AB_MAX_START_ERROR_DEG 1.0f

_Static_assert(YAW_AB_HOLD_MS + YAW_AB_TRACK_MS < YAW_AB_PASS_MS, "Yaw A/B trajectory exceeds one pass");

typedef struct
{
    uint32_t samples;
    uint32_t saturated_samples;
    float start_error_deg;
    float error_deg_sq_sum;
    float rms_error_deg;
    float peak_error_deg;
    float peak_torque_nm;
} YawAbResult;

typedef struct
{
    uint32_t samples;
    float mean_rate_rad_s;
    float mean_feedback_nm;
    float mean_command_nm;
    uint32_t tracking_samples;
} YawFrictionResult;

volatile uint32_t yaw_identification_run; /* Watch: 1 辨识，2 惯量前馈对照，3/4 正反向静摩擦，5/6 正反向动摩擦，0 停止。 */
volatile float yaw_ab_trial_inertia_kg_m2 = 0.035f;
float yaw_ab_used_inertia_kg_m2;
YawAbResult yaw_ab_result[2]; /* [0] 无惯量前馈，[1] 有惯量前馈。 */
AxisIdentification yaw_identification;
AxisBreakawayResult yaw_breakaway_result[2]; /* [0] 正向，[1] 反向。 */
YawFrictionResult yaw_friction_result[2][2]; /* 第一维正/反向，第二维低/高速。 */
AxisIdentificationSample yaw_identification_samples[YAW_IDENTIFICATION_SAMPLE_CAPACITY];

static const AxisIdentificationConfig yaw_identification_config = {
    .excitation_nm = 0.20f,
    .torque_limit_nm = 1.0f,
    .start_position_rad = 0.35f,
    .travel_limit_rad = 0.60f,
    .start_rate_rad_s = 0.15f,
    .rate_limit_rad_s = 1.5f,
    .chip_ms = YAW_IDENTIFICATION_CHIP_MS,
    .sample_ms = 10U,
};

/* 2026-12-11 将本车 Yaw 惯导、驱动器和双环接入独立的轴辨识试车固件。 */
void control_task(void *argument)
{
    (void) argument;
    yaw_control_init();
    uint32_t last_enable_ms = bsp_time_ms();
    can_send_yaw_enable();
    uint32_t last_tx_failed = fdcan_diagnostics[1].tx_failed;
    TickType_t last_wake = xTaskGetTickCount();
    float hold_angle_deg = 0.0f;
    uint32_t run_mode = 0U;
    uint32_t previous_pass = 0U;
    AxisBreakaway breakaway = { 0 };

    for (;;)
    {
        RemoteInfo remote;
        YawInput input;
        remote_chassis_snapshot(&remote);
        can_yaw_input_snapshot(&input);
        input.joint_rate_rad_s = NAN; /* 辨识只测反馈与惯量前馈，不叠加起步补偿。 */
        const uint32_t key = __get_PRIMASK();
        __disable_irq();
        const DmMotorData motor = dm_yaw_motor.data;
        __set_PRIMASK(key);

        const uint32_t now = bsp_time_ms();
        const uint32_t tx_failed = fdcan_diagnostics[1].tx_failed;
        const float direction = chassis_calibration.gimbal_yaw_direction;
        const float position_rad = remainderf(motor.position - chassis_calibration.gimbal_yaw_zero_rad, 2.0f * PI) * direction;
        const bool feedback_valid = !remote_is_online(&remote) && tx_failed == last_tx_failed &&
                                    (direction == 1.0f || direction == -1.0f) &&
                                    yaw_input_is_online(&input, now) && !input.imu_stale && !input.relock_hold &&
                                    motor.state == 1U && motor.last_update_ms != 0U &&
                                    (uint32_t) (now - motor.last_update_ms) < MOTOR_TIMEOUT_MS &&
                                    isfinite(input.angle_deg) && isfinite(motor.torque);
        const bool was_running = yaw_identification.status == AXIS_ID_RUNNING;
        const uint32_t request = yaw_identification_run;
        if (!yaw_identification.request_seen)
        {
            run_mode = request;
        }
        const bool ab_mode = run_mode == 2U;
        const bool breakaway_mode = run_mode == 3U || run_mode == 4U;
        const bool friction_mode = run_mode == 5U || run_mode == 6U;
        if (was_running && request != 0U && request != run_mode)
        {
            yaw_identification.status = AXIS_ID_STOPPED;
        }
        const bool requested = request != 0U && (run_mode == 1U || ab_mode || breakaway_mode || friction_mode);
        float excitation_nm;
        bool running = axis_identification_state_update(&yaw_identification, &yaw_identification_config,
                                                        requested, feedback_valid, now,
                                                        position_rad, input.gyro_rad_s, &excitation_nm);
        if (breakaway_mode)
        {
            const bool positive = run_mode == 3U;
            AxisBreakawayResult *result = &yaw_breakaway_result[positive ? 0U : 1U];
            float torque_nm = 0.0f;
            if (running)
            {
                if (!was_running)
                {
                    breakaway = (AxisBreakaway) { .start_position_rad = position_rad };
                    *result = (AxisBreakawayResult) { 0 };
                }
                yaw_identification.status = axis_breakaway_state_update(
                    &breakaway, result, now - yaw_identification.start_ms, positive ? 1.0f : -1.0f,
                    position_rad, input.gyro_rad_s, motor.torque * direction, &torque_nm);
            }
            can_send_chassis_output(false);
            can_send_yaw_output(torque_nm * direction, false, now, &last_enable_ms);
            last_tx_failed = tx_failed;
            vTaskDelayUntil(&last_wake, 1);
            continue;
        }
        if (friction_mode)
        {
            const float move_sign = run_mode == 5U ? 1.0f : -1.0f;
            YawFrictionResult *results = yaw_friction_result[run_mode == 5U ? 0U : 1U];
            if (running && !was_running)
            {
                results[0] = (YawFrictionResult) { 0 };
                results[1] = (YawFrictionResult) { 0 };
                yaw_control_init();
                /* 1 ms 速度环逐拍积分，允许积累到 0.22 N·m 以跨过台架实测起动力矩。 */
                yaw_control.vision.rate.param.ki = 0.004f;
                yaw_control.vision.rate.param.limit_integral = 55.0f;
                yaw_control.vision.rate.param.limit_output = 0.5f;
                if (fabsf(position_rad) > 0.10f)
                {
                    yaw_identification.status = AXIS_ID_OUTSIDE_START;
                }
            }
            const uint32_t elapsed_ms = now - yaw_identification.start_ms;
            if (yaw_identification.status == AXIS_ID_RUNNING)
            {
                if (fabsf(input.gyro_rad_s) >= 0.30f)
                {
                    yaw_identification.status = AXIS_ID_SPEED_LIMIT;
                }
                else if (elapsed_ms >= AXIS_FRICTION_TOTAL_MS)
                {
                    yaw_identification.status = AXIS_ID_COMPLETE;
                    for (uint32_t i = 0U; i < 2U; ++i)
                    {
                        const float target_rate_rad_s = axis_friction_reference(
                            (i + 1U) * AXIS_FRICTION_PLATEAU_MS - 1U, move_sign).rate_rad_s;
                        if (!axis_friction_plateau_valid(results[i].samples, results[i].tracking_samples,
                                                         results[i].mean_rate_rad_s, target_rate_rad_s))
                        {
                            yaw_identification.status = AXIS_ID_FRICTION_SPEED_NOT_TRACKED;
                            break;
                        }
                    }
                }
            }
            running = yaw_identification.status == AXIS_ID_RUNNING;
            const AxisFrictionReference reference = axis_friction_reference(elapsed_ms, move_sign);
            input.enabled = running;
            input.vision = true;
            input.target_deg = input.angle_deg;
            input.target_rate_rad_s = reference.rate_rad_s;
            input.target_accel_rad_s2 = 0.0f;
            const float                    torque_nm = yaw_control_update(&input, running, yaw_input_state_select(&input, now));
            const AxisIdentificationSample sample = {
                .time_ms = now,
                .motion_rx_ms = input.last_update_ms,
                .torque_rx_ms = motor.last_update_ms,
                .position_rad = position_rad,
                .rate_rad_s = input.gyro_rad_s,
                .command_nm = torque_nm,
                .feedback_nm = motor.torque * direction,
            };
            const uint32_t previous_count = yaw_identification.count;
            axis_identification_record(&yaw_identification, &yaw_identification_config, yaw_identification_samples,
                                       YAW_IDENTIFICATION_SAMPLE_CAPACITY, &sample);
            if (reference.record && yaw_identification.count != previous_count)
            {
                YawFrictionResult *result = &results[reference.plateau];
                const float count = (float) ++result->samples;
                result->mean_rate_rad_s += (sample.rate_rad_s - result->mean_rate_rad_s) / count;
                result->mean_feedback_nm += (sample.feedback_nm - result->mean_feedback_nm) / count;
                result->mean_command_nm += (sample.command_nm - result->mean_command_nm) / count;
                if (fabsf(sample.rate_rad_s - reference.rate_rad_s) <= AXIS_FRICTION_RATE_TOLERANCE_RAD_S)
                {
                    ++result->tracking_samples;
                }
            }
            can_send_chassis_output(false);
            can_send_yaw_output(running ? torque_nm * direction : 0.0f, false, now, &last_enable_ms);
            last_tx_failed = tx_failed;
            vTaskDelayUntil(&last_wake, 1);
            continue;
        }
        if (running && !was_running)
        {
            hold_angle_deg = input.angle_deg;
            if (ab_mode)
            {
                yaw_ab_result[0] = (YawAbResult) { 0 };
                yaw_ab_result[1] = (YawAbResult) { 0 };
                previous_pass = 0U;
                yaw_ab_used_inertia_kg_m2 = yaw_ab_trial_inertia_kg_m2;
                yaw_control_init();
                if (!isfinite(yaw_ab_used_inertia_kg_m2) || yaw_ab_used_inertia_kg_m2 <= 0.0f)
                {
                    yaw_identification.status = AXIS_ID_INVALID_CONFIG;
                    running = false;
                }
            }
        }
        input.vision = ab_mode;
        input.target_deg = hold_angle_deg;
        input.target_rate_rad_s = 0.0f;
        input.target_accel_rad_s2 = 0.0f;
        bool tracking = false;
        YawAbResult *result = NULL;
        if (running && ab_mode)
        {
            const uint32_t elapsed = now - yaw_identification.start_ms;
            const uint32_t pass = elapsed / YAW_AB_PASS_MS;
            const uint32_t pass_ms = elapsed % YAW_AB_PASS_MS;
            if (pass != previous_pass)
            {
                yaw_control_init();
                previous_pass = pass;
            }
            yaw_control.feedforward.inertia_kg_m2 = pass == 0U ? 0.0f : yaw_ab_used_inertia_kg_m2;
            tracking = pass_ms >= YAW_AB_HOLD_MS && pass_ms < YAW_AB_HOLD_MS + YAW_AB_TRACK_MS;
            result = &yaw_ab_result[pass];
            if (tracking)
            {
                if (result->samples == 0U)
                {
                    result->start_error_deg = remainderf(hold_angle_deg - input.angle_deg, 360.0f);
                    if (fabsf(result->start_error_deg) > YAW_AB_MAX_START_ERROR_DEG ||
                        fabsf(input.gyro_rad_s) > yaw_identification_config.start_rate_rad_s)
                    {
                        yaw_identification.status = AXIS_ID_NOT_SETTLED;
                        running = false;
                    }
                }
                const float phase_rad = (float) (pass_ms - YAW_AB_HOLD_MS) * (PI / 1000.0f);
                const AxisTrackingReference reference = axis_tracking_reference(4.0f * DEGREES_TO_RADIANS, phase_rad, PI);
                input.target_deg += reference.angle_rad / DEGREES_TO_RADIANS;
                input.target_rate_rad_s = reference.rate_rad_s;
                input.target_accel_rad_s2 = reference.accel_rad_s2;
            }
        }
        input.enabled = running;
        const float feedback_nm  = yaw_control_update(&input, running, yaw_input_state_select(&input, now));
        const float limit_nm = yaw_identification_config.torque_limit_nm;
        const float requested_nm = feedback_nm + (ab_mode ? 0.0f : excitation_nm);
        const float torque_nm = clamp_float(requested_nm, -limit_nm, limit_nm);
        if (running && tracking)
        {
            ++result->samples;
            result->error_deg_sq_sum += yaw_control.target.error_deg * yaw_control.target.error_deg;
            result->peak_error_deg = fmaxf(result->peak_error_deg, fabsf(yaw_control.target.error_deg));
            result->peak_torque_nm = fmaxf(result->peak_torque_nm, fabsf(torque_nm));
            result->saturated_samples += fabsf(requested_nm) > limit_nm;
        }
        if (ab_mode && was_running && !running)
        {
            for (uint32_t i = 0U; i < 2U; ++i)
            {
                if (yaw_ab_result[i].samples != 0U)
                {
                    yaw_ab_result[i].rms_error_deg = sqrtf(yaw_ab_result[i].error_deg_sq_sum / yaw_ab_result[i].samples);
                }
            }
        }
        can_send_chassis_output(false);
        can_send_yaw_output(running ? torque_nm * direction : 0.0f, false, now, &last_enable_ms);
        last_tx_failed = tx_failed;

        const AxisIdentificationSample sample = {
            .time_ms = now,
            .motion_rx_ms = input.last_update_ms,
            .torque_rx_ms = motor.last_update_ms,
            .position_rad = position_rad,
            .rate_rad_s = input.gyro_rad_s,
            .command_nm = torque_nm,
            .feedback_nm = motor.torque * direction,
            .excitation_nm = excitation_nm,
        };
        if (!ab_mode)
        {
            axis_identification_record(&yaw_identification, &yaw_identification_config, yaw_identification_samples,
                                       YAW_IDENTIFICATION_SAMPLE_CAPACITY, &sample);
        }
        vTaskDelayUntil(&last_wake, 1);
    }
}

#else

typedef struct
{
    float torque_nm;
    bool retry_enable;
    uint8_t relock_sequence;
    YawOutputStatus status;
    bool ready;
} YawMotorOutput;

/* 2026-12-06 记录四轮输出状态，区分原地档和反馈异常。 */
static ChassisOutputStatus chassis_output_status_select(bool remote_online, VehicleMode vehicle_mode)
{
    if (!remote_online)
    {
        return CHASSIS_OUTPUT_REMOTE_OFFLINE;
    }
    if (vehicle_mode == VEHICLE_OFF)
    {
        return CHASSIS_OUTPUT_MODE_OFF;
    }
    if (vehicle_mode == VEHICLE_STATIONARY_EXTENDED || vehicle_mode == VEHICLE_STATIONARY_FOLDED)
    {
        return CHASSIS_OUTPUT_STATIONARY;
    }
    if (!chassis.measure.imu_valid)
    {
        return CHASSIS_OUTPUT_IMU_INVALID;
    }
    if (!chassis.measure.gimbal_yaw_valid)
    {
        return CHASSIS_OUTPUT_YAW_INVALID;
    }
    return CHASSIS_OUTPUT_READY;
}

/* 2026-12-06 用闭环已检查的条件解释本周期 Yaw 输出状态。 */
static YawOutputStatus yaw_output_status_select(const RemoteInfo *remote, bool yaw_selected, bool upper_enabled,
                                               bool direction_valid, bool motor_fresh, bool motor_ready)
{
    if (yaw_control.status.active)
    {
        return YAW_OUTPUT_READY;
    }
    if (!yaw_selected)
    {
        return remote_is_online(remote) ? YAW_OUTPUT_MODE_OFF : YAW_OUTPUT_REMOTE_OFFLINE;
    }
    if (!yaw_control.status.input_online)
    {
        return YAW_OUTPUT_INPUT_OFFLINE;
    }
    if (!upper_enabled)
    {
        return YAW_OUTPUT_UPPER_DISABLED;
    }
    if (!direction_valid)
    {
        return YAW_OUTPUT_DIRECTION_INVALID;
    }
    if (!motor_fresh)
    {
        return YAW_OUTPUT_MOTOR_OFFLINE;
    }
    if (!motor_ready)
    {
        return YAW_OUTPUT_MOTOR_NOT_READY;
    }
    return YAW_OUTPUT_WAIT_RELOCK;
}

/* 2026-12-06 用当前遥控、上板反馈和驱动状态更新 Yaw 双环及重锁请求。 */
static YawMotorOutput yaw_motor_output_update(const RemoteInfo *remote, bool yaw_selected, YawRelock *relock)
{
    YawInput input;
    can_yaw_input_snapshot(&input);
    const uint32_t key = __get_PRIMASK();
    __disable_irq();
    const uint8_t  motor_state      = dm_yaw_motor.data.state;
    const float    motor_rate_rad_s = dm_yaw_motor.data.velocity;
    const uint32_t feedback_ms      = dm_yaw_motor.data.last_update_ms;
    __set_PRIMASK(key);

    const uint32_t now             = bsp_time_ms();
    const float    direction       = chassis_calibration.gimbal_yaw_direction;
    const bool     direction_valid = direction == 1.0f || direction == -1.0f;
    const bool     motor_fresh     = feedback_ms != 0U && (uint32_t) (now - feedback_ms) < MOTOR_TIMEOUT_MS;
    const bool     motor_ready     = motor_fresh && motor_state == 1U;

    input.joint_rate_rad_s                   = motor_rate_rad_s * direction;
    const YawInputState input_state          = yaw_input_state_select(&input, now);
    const bool          yaw_allowed          = yaw_selected && direction_valid;
    const bool          yaw_enable_requested = yaw_allowed && input.enabled;
    const uint8_t       relock_sequence      = yaw_relock_state_update(relock, &input, motor_ready, yaw_enable_requested, input_state.online, now);
    const float         torque_nm            = yaw_control_update(&input, yaw_allowed && motor_ready && !relock->pending, input_state);
    return (YawMotorOutput) {
        .torque_nm       = direction_valid ? torque_nm * direction : 0.0f,
        .retry_enable    = motor_fresh && motor_state == 0U && yaw_enable_requested && yaw_control.status.input_online,
        .relock_sequence = relock_sequence,
        .status          = yaw_output_status_select(remote, yaw_selected, input.enabled, direction_valid, motor_fresh, motor_ready),
        .ready           = yaw_control.status.active && input_state.feedforward_available,
    };
}

/* 2026-12-06 同一周期计算底盘和 Yaw 的输出，再交给 CAN（控制器局域网）发送。 */
void control_task(void *argument)
{
    chassis_init();
    uint32_t last_yaw_enable_ms = bsp_time_ms();
    YawRelock yaw_relock = { 0 };
    can_send_yaw_enable();
    yaw_control_init();
    TickType_t last_wake = xTaskGetTickCount();

    for (;;)
    {
        RemoteInfo snapshot;
        remote_chassis_snapshot(&snapshot);
        const VehicleMode vehicle_mode = chassis_update(&snapshot);
        const YawMotorOutput yaw = yaw_motor_output_update(&snapshot, vehicle_mode != VEHICLE_OFF, &yaw_relock);
        control_diagnostics = (ControlDiagnostics) {
            .chassis_output_status = chassis_output_status_select(remote_is_online(&snapshot), vehicle_mode),
            .yaw_output_status = yaw.status,
        };
        can_send_yaw_status(yaw.relock_sequence, yaw.ready); /* CAN1 0x312，回给上板的重锁请求与 Yaw 就绪。 */
        can_send_yaw_motor_data(); /* CAN1 0x314，向上板转发 Yaw 电机位置。 */
        can_send_yaw_output(yaw.torque_nm, yaw.retry_enable, bsp_time_ms(), &last_yaw_enable_ms); /* CAN2 0x001，Yaw 电机使能或力矩。 */
        can_send_chassis_output(chassis.status.mode != CHASSIS_MODE_OFF); /* CAN3 0x200，底盘四轮电流。 */
        can_send_supercap_output(); /* CAN2 0x210，超电功率上限、缓冲能量与使能请求。 */
        usart_vofa_justfloat_transmit(chassis.target.motor_rpm[0], chassis.measure.motor_rpm[0], (float) chassis.output.wheel_current_raw[0]);

        vTaskDelayUntil(&last_wake, 1); /* 固定 1 kHz，不随本次执行时间漂移 */
    }
}

#endif
