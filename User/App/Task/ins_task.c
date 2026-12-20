/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : ins_task.c
  * @brief          : INS task
  * @author         : GrassFan Wang
  * @date           : 2025/01/22
  * @version        : v1.0
  ******************************************************************************
  * @attention      : None
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "FreeRTOS.h"
#include "task.h"
#include "ins_task.h"
#include "clamp.h"
#include "bsp_tick.h"
#include "bmi088.h"
#include "imu_calibration_store.h"
#include "lpf.h"
#include "pid.h"
#include "ins_config.h"
#include "quaternion.h"
#include "vqf.h"
#include "bsp_pwm.h"
#include "main.h"
#include <math.h>
#include <string.h>

/* 模块职责：按任务周期串行采样 BMI088、控制加热、更新姿态并处理人工标定。
 * INS 独占本传感器事务与标定统计；保存由 imu_calibration_store 管理，
 * 是否允许整车运动由应用决定，不能把 ins_info.valid 当成模板自带电机安全门。 */

/* Temperature control parameters: temperatures in degrees Celsius, PWM in compare counts. */
#define INS_TEMP_TARGET_C          40.0f
#define INS_TEMP_CUTOFF_C          60.0f

/**
  * @brief the structure that contains the information for the INS.
  */
InsInfo ins_info;

/* 上次单圈角和累计圈数用于计算连续 Yaw。 */
static float last_yaw_deg;
static int16_t yaw_turn_count;

/**
  * @brief the array that contains the data of LPF2p coefficients.
  */
#if INS_ALGORITHM == INS_ALGORITHM_EKF
static float ins_lpf2p_alpha[3] = { 1.929454039488895f, -0.93178349823448126f,
                                    0.002329458745586203f };

/**
  * @brief the structure that contains the Information of accel LPF2p.
  */
static LowPassFilter2pInfo ins_accel_pf2p[3];

/**
  * @brief the Initialize data of state transition matrix.
  */
static float quaternion_ekf_a_data[36] = { 1, 0, 0, 0, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0, 1, 0, 0, 0,
                                           0, 0, 0, 1, 0, 0, 0, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0, 1 };

/**
  * @brief the Initialize data of posteriori covariance matrix.
  */
static float quaternion_ekf_p_data[36] = {
    100000, 0.1, 0.1,    0.1, 0.1, 0.1, 0.1, 100000, 0.1, 0.1,    0.1, 0.1,
    0.1,    0.1, 100000, 0.1, 0.1, 0.1, 0.1, 0.1,    0.1, 100000, 0.1, 0.1,
    0.1,    0.1, 0.1,    0.1, 100, 0.1, 0.1, 0.1,    0.1, 0.1,    0.1, 100
};

#else
VqfInfo vqf_info; /* 仅 INS 任务更新；调试可观察 q、bias、restDetected、fault。 */
#endif

/**
  * @brief the structure that contains the Information of temperature Control pid.
  */
PidInfo imu_temp_pid;

/**
 * @brief Initializes the ins_task.
 */
static void ins_task_init(void);

/**
  * @brief  Control the BMI088 temperature
  */
static void bmi088_temp_control(float temp);

#if INS_TIMING_ENABLE
volatile InsTimingInfo ins_timing_info;
static uint32_t ins_loop_start;
static uint32_t ins_previous_loop_start;

static bool ins_read_imu(void)
{
    const uint32_t start = DWT->CYCCNT;
    const bool ok = bmi088_info_update(&bmi088_info);
    ins_timing_info.sample_cycles = DWT->CYCCNT - start;
    if (ins_timing_info.sample_cycles > ins_timing_info.max_sample_cycles)
    {
        ins_timing_info.max_sample_cycles = ins_timing_info.sample_cycles;
    }
    return ok;
}
#else
#define ins_read_imu() bmi088_info_update(&bmi088_info)
#endif

/* 超时后跳过已错过的调度点，避免连续读取旧样本并挤占低优先级任务。 */
static void ins_wait_next_tick(TickType_t *last_wake)
{
#if INS_TIMING_ENABLE
    ins_timing_info.work_cycles = DWT->CYCCNT - ins_loop_start;
    if (ins_timing_info.work_cycles > ins_timing_info.max_work_cycles)
    {
        ins_timing_info.max_work_cycles = ins_timing_info.work_cycles;
    }
    if (ins_timing_info.work_cycles >= SystemCoreClock / 1000U)
    {
        ins_timing_info.overruns++;
    }
    ins_timing_info.iterations++;
    if (ins_timing_info.iterations % 1000U == 0U)
    {
        ins_timing_info.stack_free_words = uxTaskGetStackHighWaterMark(NULL);
    }
#endif
    const TickType_t now = xTaskGetTickCount();
    if ((TickType_t) (now - *last_wake) >= 1U)
    {
        *last_wake = now;
    }
    vTaskDelayUntil(last_wake, 1);
}

volatile InsCalibrationInfo ins_calibration_info;
static bool ins_solver_fault_latched;
static bool ins_calibration_flash_pause;

#if IMU_CALIBRATION_ENABLE
static bool calibration_ready;
static struct
{
    uint32_t request_ms, sample_start_ms, stable_start_ms;
    uint32_t count, attempts;
    bool stable;
    float gyro_mean[3], gyro_m2[3], accel_mean[3], accel_m2[3], offset_sum[3];
} calibration;

static void ins_calibration_window_reset(void)
{
    calibration.count = 0;
    memset(calibration.gyro_mean, 0, sizeof(calibration.gyro_mean));
    memset(calibration.gyro_m2, 0, sizeof(calibration.gyro_m2));
    memset(calibration.accel_mean, 0, sizeof(calibration.accel_mean));
    memset(calibration.accel_m2, 0, sizeof(calibration.accel_m2));
    ins_calibration_info.window_samples = 0;
}

static bool ins_attitude_fault(void)
{
#if INS_ALGORITHM == INS_ALGORITHM_VQF
    return vqf_info.fault;
#else
    return quaternion_info.fault;
#endif
}
#endif

bool ins_request_calibration(void)
{
#if IMU_CALIBRATION_ENABLE
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    const bool accepted = calibration_ready && !ins_calibration_info.request
        && bmi088_info.init_status == BMI088_NO_ERROR
        && !ins_solver_fault_latched && !ins_attitude_fault()
        && ins_calibration_info.state != INS_CALIBRATION_WARMING
        && ins_calibration_info.state != INS_CALIBRATION_SAMPLING;
    if (accepted)
    {
        ins_calibration_info.request = true;
    }
    __set_PRIMASK(primask);
    return accepted;
#else
    return false;
#endif
}

static void ins_calibration_fault(void)
{
#if IMU_CALIBRATION_ENABLE
    if (ins_calibration_info.request || ins_calibration_info.state == INS_CALIBRATION_WARMING
        || ins_calibration_info.state == INS_CALIBRATION_SAMPLING)
    {
        ins_calibration_info.state = INS_CALIBRATION_FAILED;
    }
#endif
    ins_calibration_info.request = false;
}

static void ins_calibration_state_update(uint32_t now_ms)
{
#if IMU_CALIBRATION_ENABLE
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    const bool begin = ins_calibration_info.request && calibration_ready
        && bmi088_info.init_status == BMI088_NO_ERROR
        && !ins_solver_fault_latched && !ins_attitude_fault()
        && ins_calibration_info.state != INS_CALIBRATION_WARMING
        && ins_calibration_info.state != INS_CALIBRATION_SAMPLING;
    ins_calibration_info.request = false;
    if (begin)
    {
        ins_calibration_info = (InsCalibrationInfo){
            .state = INS_CALIBRATION_WARMING,
            .saved = ins_calibration_info.saved,
        };
    }
    __set_PRIMASK(primask);
    if (begin)
    {
        memset(&calibration, 0, sizeof(calibration));
        calibration.request_ms = now_ms;
    }
    if (ins_calibration_info.state != INS_CALIBRATION_WARMING
        && ins_calibration_info.state != INS_CALIBRATION_SAMPLING)
    {
        return;
    }
    if (!bmi088_info.data_valid || !isfinite(bmi088_info.temperature))
    {
        ins_calibration_info.state = INS_CALIBRATION_FAILED;
        return;
    }
    if ((uint32_t)(now_ms - calibration.request_ms) >= IMU_CALIBRATION_WARM_TIMEOUT_MS)
    {
        ins_calibration_info.state = INS_CALIBRATION_FAILED;
        return;
    }
    const bool warm = fabsf(bmi088_info.temperature - INS_TEMP_TARGET_C)
                      <= IMU_CALIBRATION_TEMP_TOLERANCE_C;
    if (!warm)
    {
        calibration.stable = false;
        calibration.attempts = 0;
        memset(calibration.offset_sum, 0, sizeof(calibration.offset_sum));
        ins_calibration_window_reset();
        ins_calibration_info.accepted_windows = 0;
        ins_calibration_info.total_samples = 0;
        ins_calibration_info.state = INS_CALIBRATION_WARMING;
        return;
    }
    if (ins_calibration_info.state == INS_CALIBRATION_WARMING)
    {
        if (!calibration.stable)
        {
            calibration.stable = true;
            calibration.stable_start_ms = now_ms;
        }
        if ((uint32_t)(now_ms - calibration.stable_start_ms) < IMU_CALIBRATION_TEMP_STABLE_MS)
        {
            return;
        }
        calibration.sample_start_ms = now_ms;
        ins_calibration_info.state = INS_CALIBRATION_SAMPLING;
    }
    if ((uint32_t)(now_ms - calibration.sample_start_ms) >= IMU_CALIBRATION_SAMPLE_TIMEOUT_MS
        || calibration.attempts >= IMU_CALIBRATION_MAX_SAMPLES)
    {
        ins_calibration_info.state = INS_CALIBRATION_FAILED;
        return;
    }
    calibration.attempts++;
    const float gyro[3] = { bmi088_info.gyro[0] + bmi088_info.offsets_gyro_x,
                            bmi088_info.gyro[1] + bmi088_info.offsets_gyro_y,
                            bmi088_info.gyro[2] + bmi088_info.offsets_gyro_z };
    float accel_norm2 = 0.0f;
    bool still = true;
    for (uint8_t axis = 0; axis < 3U; axis++)
    {
        still = still && isfinite(gyro[axis]) && isfinite(bmi088_info.accel[axis])
                && fabsf(gyro[axis]) <= IMU_CALIBRATION_MAX_GYRO_RAD_S;
        accel_norm2 += bmi088_info.accel[axis] * bmi088_info.accel[axis];
    }
    still = still && isfinite(accel_norm2)
            && fabsf(sqrtf(accel_norm2) - GRAVITY_ACCEL) <= IMU_CALIBRATION_ACCEL_ERROR_M_S2;
    if (!still)
    {
        ins_calibration_window_reset();
    }
    else
    {
        calibration.count++;
        for (uint8_t axis = 0; axis < 3U; axis++)
        {
            float delta = gyro[axis] - calibration.gyro_mean[axis];
            calibration.gyro_mean[axis] += delta / (float)calibration.count;
            calibration.gyro_m2[axis] += delta * (gyro[axis] - calibration.gyro_mean[axis]);
            delta = bmi088_info.accel[axis] - calibration.accel_mean[axis];
            calibration.accel_mean[axis] += delta / (float)calibration.count;
            calibration.accel_m2[axis] += delta * (bmi088_info.accel[axis] - calibration.accel_mean[axis]);
        }
        if (calibration.count >= IMU_CALIBRATION_SAMPLES)
        {
            for (uint8_t axis = 0; axis < 3U; axis++)
            {
                const float std = sqrtf(fmaxf(0.0f, calibration.gyro_m2[axis]
                                                       / (float)(calibration.count - 1U)));
                ins_calibration_info.gyro_std_rad_s[axis] = std;
                still = still && std <= IMU_CALIBRATION_GYRO_STD_RAD_S
                    && calibration.accel_m2[axis] / (float)(calibration.count - 1U)
                       <= IMU_CALIBRATION_ACCEL_STD_M_S2 * IMU_CALIBRATION_ACCEL_STD_M_S2;
            }
            if (still)
            {
                for (uint8_t axis = 0; axis < 3U; axis++)
                {
                    calibration.offset_sum[axis] += calibration.gyro_mean[axis];
                }
                ins_calibration_info.accepted_windows++;
                calibration.attempts = 0;
            }
            ins_calibration_window_reset();
        }
    }
    ins_calibration_info.window_samples = calibration.count;
    ins_calibration_info.total_samples = ins_calibration_info.accepted_windows
                                        * IMU_CALIBRATION_SAMPLES + calibration.count;
    if (ins_calibration_info.accepted_windows >= IMU_CALIBRATION_WINDOWS)
    {
        float offset[3];
        for (uint8_t axis = 0; axis < 3U; axis++)
        {
            offset[axis] = calibration.offset_sum[axis] / (float)IMU_CALIBRATION_WINDOWS;
        }
        /* 单 Bank Flash 擦写可能暂停代码执行：先关加热，成功保存后才换偏置。 */
        heat_power_control(0);
        pid_clear(&imu_temp_pid);
        ins_info.valid = false;
        ins_calibration_flash_pause = true;
        const bool saved = imu_calibration_store_save(offset, bmi088_info.temperature);
        /* 擦写期间调试器重复置位也视为忙时请求，不在成功后再启动一轮。 */
        ins_calibration_info.request = false;
        if (!saved)
        {
            ins_calibration_info.state = INS_CALIBRATION_SAVE_FAILED;
        }
        else if (bmi088_set_gyro_offset(&bmi088_info, offset))
        {
#if INS_ALGORITHM == INS_ALGORITHM_VQF
            vqf_reset_bias(&vqf_info);
#endif
            ins_calibration_info.saved = true;
            ins_calibration_info.state = INS_CALIBRATION_SUCCEEDED;
        }
        else
        {
            ins_calibration_info.state = INS_CALIBRATION_FAILED;
        }
    }
#else
    ins_calibration_info.request = false;
    (void)now_ms;
#endif
}

/* 2026-12-12 清除已发布的惯导（INS）数据和连续航向回绕状态。 */
static void ins_clear_output(void)
{
    memset(&ins_info, 0, sizeof(ins_info));
    last_yaw_deg = 0.0f;
    yaw_turn_count = 0;
}

/* USER CODE BEGIN Header_INS_Task */
/**
  * @brief  Function implementing the StartINSTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_INS_Task */
void ins_task(void *argument)
{
    /* USER CODE BEGIN ins_task */
    /* Initializes the ins_task. */
    ins_task_init();

    TickType_t ins_task_sys_tick = xTaskGetTickCount();
    uint32_t   last_temp_ms      = HAL_GetTick() - 5U;
    bool       solver_fault      = false;
    uint32_t   last_cycles       = 0;
    (void) delay_get_dt_s(&last_cycles);

    /* Infinite loop */
    for (;;)
    {
#if INS_TIMING_ENABLE
        ins_loop_start = DWT->CYCCNT;
        if (ins_timing_info.iterations != 0U)
        {
            ins_timing_info.period_cycles = ins_loop_start - ins_previous_loop_start;
            if (ins_timing_info.period_cycles > ins_timing_info.max_period_cycles)
            {
                ins_timing_info.max_period_cycles = ins_timing_info.period_cycles;
            }
        }
        ins_previous_loop_start = ins_loop_start;
#endif
        /* 用实测间隔积分：任务被高优先级任务或中断推迟时，固定写 0.001 s 会积错角度 */
        float dt = delay_get_dt_s(&last_cycles);

        /* Update the BMI088 measurement */
        if (solver_fault || !ins_read_imu())
        {
            ins_calibration_fault();
            heat_power_control(0);
            pid_clear(&imu_temp_pid);
            ins_clear_output();
            ins_wait_next_tick(&ins_task_sys_tick);
            continue;
        }

        const uint32_t now_ms = HAL_GetTick();
        if ((uint32_t) (now_ms - last_temp_ms) >= 5U)
        {
            last_temp_ms = now_ms;
            bmi088_temp_control(bmi088_info.temperature);
        }
        ins_calibration_state_update(HAL_GetTick());
        if (ins_calibration_flash_pause)
        {
            ins_calibration_flash_pause = false;
            /* 丢弃保存前那帧，重置周期基准，避免把擦写停顿积分成转动。 */
            (void) delay_get_dt_s(&last_cycles);
            ins_task_sys_tick = xTaskGetTickCount();
            ins_wait_next_tick(&ins_task_sys_tick);
            continue;
        }
        if (!bmi088_info.offsets_init)
        {
            ins_clear_output();
            ins_wait_next_tick(&ins_task_sys_tick);
            continue;
        }

        /* VQF 使用内部加速度滤波；EKF 保留原有二阶低通。 */
#if INS_ALGORITHM == INS_ALGORITHM_EKF
        ins_info.imu.accel_m_s2[0] = low_pass_filter2p_update(&ins_accel_pf2p[0], bmi088_info.accel[0]);
        ins_info.imu.accel_m_s2[1] = low_pass_filter2p_update(&ins_accel_pf2p[1], bmi088_info.accel[1]);
        ins_info.imu.accel_m_s2[2] = low_pass_filter2p_update(&ins_accel_pf2p[2], bmi088_info.accel[2]);

#else
        memcpy(ins_info.imu.accel_m_s2, bmi088_info.accel, sizeof(ins_info.imu.accel_m_s2));
#endif

        /* 姿态解算使用 BMI088 三轴角速度，单位 rad/s。 */
        ins_info.imu.gyro_rad_s[0] = bmi088_info.gyro[0];
        ins_info.imu.gyro_rad_s[1] = bmi088_info.gyro[1];
        ins_info.imu.gyro_rad_s[2] = bmi088_info.gyro[2];

        float angles[3]; /* 与原 EKF 一致：[yaw, 绕 Y 倾角, 绕 X 倾角]，单位 rad。 */
#if INS_TIMING_ENABLE
        const uint32_t solver_start = DWT->CYCCNT;
#endif
#if INS_ALGORITHM == INS_ALGORITHM_VQF
        bool attitude_ok = vqf_update(&vqf_info, ins_info.imu.gyro_rad_s, ins_info.imu.accel_m_s2, dt);
        if (attitude_ok && !vqf_info.ready)
        {
            ins_info.valid = false;
            ins_wait_next_tick(&ins_task_sys_tick);
            continue;
        }
        const float *q = vqf_info.q;
        angles[0] = atan2f(2.0f * (q[0]*q[3] + q[1]*q[2]), 1.0f - 2.0f * (q[2]*q[2] + q[3]*q[3]));
        angles[1] = asinf(fminf(1.0f, fmaxf(-1.0f, 2.0f * (q[0]*q[2] - q[1]*q[3]))));
        angles[2] = atan2f(2.0f * (q[0]*q[1] + q[2]*q[3]), 1.0f - 2.0f * (q[1]*q[1] + q[2]*q[2]));
#else
        quaternion_ekf_update(&quaternion_info, ins_info.imu.gyro_rad_s, ins_info.imu.accel_m_s2, dt);
        bool attitude_ok = !quaternion_info.fault;
        memcpy(angles, quaternion_info.euler_angle, sizeof(angles));
#endif
#if INS_TIMING_ENABLE
        ins_timing_info.solver_cycles = DWT->CYCCNT - solver_start;
        if (ins_timing_info.solver_cycles > ins_timing_info.max_solver_cycles)
        {
            ins_timing_info.max_solver_cycles = ins_timing_info.solver_cycles;
        }
#endif
        if (!attitude_ok || !isfinite(angles[0]) || !isfinite(angles[1]) || !isfinite(angles[2]))
        {
            solver_fault = true;
            ins_solver_fault_latched = true;
            ins_calibration_fault();
            heat_power_control(0);
            pid_clear(&imu_temp_pid);
            ins_clear_output();
            ins_wait_next_tick(&ins_task_sys_tick);
            continue;
        }
        ins_info.valid = true;

        /* 2026-12-11 发布标准 ZYX 欧拉角，底盘角度另按安装轴映射。 */
        ins_info.imu.euler_zyx_rad.roll_x  = angles[2];
        ins_info.imu.euler_zyx_rad.pitch_y = angles[1];
        ins_info.imu.euler_zyx_rad.yaw_z   = angles[0];

        /* 按安装轴发布工程角度，同时提供 rad 和 °。 */
        ins_info.control.angle_rad.pitch = angles[IMU_ANGLE_INDEX_PITCH];
        ins_info.control.angle_rad.yaw   = angles[IMU_ANGLE_INDEX_YAW];
        ins_info.control.angle_rad.roll  = angles[IMU_ANGLE_INDEX_ROLL];
        ins_info.control.angle_deg.pitch = ins_info.control.angle_rad.pitch * RADIANS_TO_DEGREES;
        ins_info.control.angle_deg.yaw   = ins_info.control.angle_rad.yaw * RADIANS_TO_DEGREES;
        ins_info.control.angle_deg.roll  = ins_info.control.angle_rad.roll * RADIANS_TO_DEGREES;

        /* Update the yaw total angle */
        if (ins_info.control.angle_deg.yaw - last_yaw_deg < -180.f)
        {
            yaw_turn_count++;
        }
        else if (ins_info.control.angle_deg.yaw - last_yaw_deg > 180.f)
        {
            yaw_turn_count--;
        }
        last_yaw_deg = ins_info.control.angle_deg.yaw;

        ins_info.control.angle_deg.yaw_total = ins_info.control.angle_deg.yaw + yaw_turn_count * 360.f;

        /* 同时提供按云台轴名映射的角速度，单位 °/s。 */
        ins_info.control.rate_deg_s.pitch = ins_info.imu.gyro_rad_s[IMU_GYRO_INDEX_PITCH] * RADIANS_TO_DEGREES;
        ins_info.control.rate_deg_s.yaw   = ins_info.imu.gyro_rad_s[IMU_GYRO_INDEX_YAW] * RADIANS_TO_DEGREES;
        ins_info.control.rate_deg_s.roll  = ins_info.imu.gyro_rad_s[IMU_GYRO_INDEX_ROLL] * RADIANS_TO_DEGREES;
        ins_info.last_update_ms = HAL_GetTick();

        ins_wait_next_tick(&ins_task_sys_tick);
    }
    /* USER CODE END ins_task */
}
//------------------------------------------------------------------------------
/**
 * @brief Initializes the ins_task.
 */
static void ins_task_init(void)
{
    ins_clear_output();
#if INS_TIMING_ENABLE
    memset((void *)&ins_timing_info, 0, sizeof(ins_timing_info));
    ins_previous_loop_start = 0U;
#endif
    ins_solver_fault_latched = false;
    ins_calibration_flash_pause = false;
    ins_calibration_info.request = false;
    bmi088_info.offsets_init = false;
#if IMU_CALIBRATION_MODE == IMU_CALIBRATION_FIXED_OFFSET
    const float fixed_offset[3] = { IMU_FIXED_GYRO_OFFSET_X_RAD_S, IMU_FIXED_GYRO_OFFSET_Y_RAD_S, IMU_FIXED_GYRO_OFFSET_Z_RAD_S };
    const bool saved = false;
    const InsCalibrationState state = bmi088_set_gyro_offset(&bmi088_info, fixed_offset)
        ? INS_CALIBRATION_DISABLED : INS_CALIBRATION_FAILED;
#else
    float saved_offset[3];
    const bool saved = imu_calibration_store_load(saved_offset)
                    && bmi088_set_gyro_offset(&bmi088_info, saved_offset);
#if IMU_CALIBRATION_ENABLE
    calibration_ready = false;
    memset(&calibration, 0, sizeof(calibration));
    const InsCalibrationState state = INS_CALIBRATION_IDLE;
#else
    const InsCalibrationState state = saved ? INS_CALIBRATION_DISABLED : INS_CALIBRATION_REQUIRED;
#endif
#endif
    ins_calibration_info = (InsCalibrationInfo){ .state = state, .saved = saved };

#if INS_ALGORITHM == INS_ALGORITHM_EKF
    /* Initializes the Second order lowpass filter  */
    low_pass_filter2p_init(&ins_accel_pf2p[0], ins_lpf2p_alpha);
    low_pass_filter2p_init(&ins_accel_pf2p[1], ins_lpf2p_alpha);
    low_pass_filter2p_init(&ins_accel_pf2p[2], ins_lpf2p_alpha);

#endif

    /* Initializes the temperature Control pid  */
    pid_init_with_param(&imu_temp_pid, PID_POSITION, &imu_temp_pid_defaults);

#if INS_ALGORITHM == INS_ALGORITHM_VQF
    if (!vqf_init(&vqf_info, 0.001f))
    {
        ins_solver_fault_latched = true;
    }
#else
    /* Initializes the Quaternion EKF */
    quaternion_ekf_init(&quaternion_info, 10.f, 0.001f, 1000000.f, quaternion_ekf_a_data,
                        quaternion_ekf_p_data);
#endif
#if IMU_CALIBRATION_ENABLE
    calibration_ready = true;
#endif
}
//------------------------------------------------------------------------------
/**
  * @brief  Control the BMI088 temperature
  * @param  temp  measure of the BMI088 temperature
  * @retval none
  */
static void bmi088_temp_control(float temp)
{
    if (!bmi088_info.data_valid || !isfinite(temp) || temp >= INS_TEMP_CUTOFF_C)
    {
        pid_clear(&imu_temp_pid);
        heat_power_control(0);
        return;
    }
    pid_calculate(&imu_temp_pid, INS_TEMP_TARGET_C, temp);

    imu_temp_pid.output = clamp_float(imu_temp_pid.output, 0.0f, imu_temp_pid.param.limit_output);

    heat_power_control((uint16_t) (imu_temp_pid.output));
}
//------------------------------------------------------------------------------
