/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : ins_task.h
  * @brief          : INS task
  * @author         : Yan Yuanbin
  * @date           : 2023/04/27
  * @version        : v1.0
  ******************************************************************************
  * @attention      : None
  ******************************************************************************
  */
/* USER CODE END Header */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef INS_TASK_H
#define INS_TASK_H

/* Includes ------------------------------------------------------------------*/
#include "stdint.h"
#include <stdbool.h>
#include "pid.h"

#ifdef __cplusplus
extern "C"
{
#endif


/* Exported types ------------------------------------------------------------*/
/**
 * @brief 底盘惯性导航系统（INS）的姿态与 BMI088 测量值。
 * 欧拉角和陀螺仪的轴索引分别见 config.h 的 IMU_ANGLE_INDEX_* 和 IMU_GYRO_INDEX_*。
 */
typedef struct
{
    /* 最近一次姿态更新的状态。 */
    bool     valid;         /*!< 最近一次完整 IMU 采样和姿态解算有效 */
    uint32_t last_update_ms; /*!< 最近一次完整姿态发布时的 HAL 时间戳，ms。 */

    /* 按安装轴映射的控制量。 */
    struct
    {
        /* 按安装轴映射后的控制角，rad。 */
        struct
        {
            float pitch;
            float yaw; /* 单圈航向角。 */
            float roll;
        } angle_rad;

        /* 同一组控制角，度。 */
        struct
        {
            float pitch;
            float yaw;       /* 单圈航向角。 */
            float roll;
            float yaw_total; /* 连续航向角，含累计圈数。 */
        } angle_deg;

        /* 按安装轴映射的角速度，°/s。 */
        struct
        {
            float pitch;
            float yaw;
            float roll;
        } rate_deg_s;
    } control;

    /* IMU 坐标系的姿态与传感器测量。 */
    struct
    {
        /* 标准 ZYX 欧拉角，rad。 */
        struct
        {
            float roll_x;
            float pitch_y;
            float yaw_z;
        } euler_zyx_rad;

        float gyro_rad_s[3]; /* XYZ 角速度，已扣除零偏。 */
        float accel_m_s2[3]; /* XYZ 加速度，含重力，EKF 模式经二阶低通。 */
    } imu;
} InsInfo;

/* Externs---------------------------------------------------------*/
extern InsInfo ins_info;

#define INS_FEEDBACK_TIMEOUT_MS 50U

#ifndef INS_TIMING_ENABLE
#define INS_TIMING_ENABLE 0
#endif
#if INS_TIMING_ENABLE
/* DWT 周期统计；运行中的调试读取可能跨帧，换算时间使用 SystemCoreClock。 */
typedef struct
{
    uint32_t iterations;
    uint32_t period_cycles, max_period_cycles;
    uint32_t sample_cycles, max_sample_cycles;
    uint32_t solver_cycles, max_solver_cycles;
    uint32_t work_cycles, max_work_cycles;
    uint32_t overruns;
    uint32_t stack_free_words;
} InsTimingInfo;
extern volatile InsTimingInfo ins_timing_info;
#endif

typedef enum
{
    INS_CALIBRATION_DISABLED,
    INS_CALIBRATION_IDLE,
    INS_CALIBRATION_WARMING,
    INS_CALIBRATION_SAMPLING,
    INS_CALIBRATION_SUCCEEDED,
    INS_CALIBRATION_FAILED,
    INS_CALIBRATION_REQUIRED,    /*!< 比赛模式缺少有效保存记录，姿态未就绪 */
    INS_CALIBRATION_SAVE_FAILED, /*!< 本次保存失败，未应用新零偏 */
} InsCalibrationState;

typedef struct
{
    InsCalibrationState state; /*!< 零偏加载或人工标定流程当前阶段。 */
    uint32_t accepted_windows; /*!< 已通过静止质量检查的窗口数。 */
    uint32_t window_samples; /*!< 当前质量检查窗口的样本数。 */
    uint32_t total_samples; /*!< 本轮标定累计采样数。 */
    float gyro_std_rad_s[3]; /*!< X/Y/Z 陀螺窗口标准差，rad/s，用于判断是否静止。 */
    bool request; /*!< 调试器置 true，INS 消费后清零；忙时、故障或固定模式忽略 */
    bool saved;   /*!< 当前应用的零偏已从 Flash 加载，或已保存并回读验证 */
} InsCalibrationInfo;

/* Watch 写 request，其余字段由 INS 更新。多字段读取不是原子快照。 */
extern volatile InsCalibrationInfo ins_calibration_info;

/* 仅调试模式接受请求，实际工作由 INS 任务执行；不阻塞，不在 ISR 调用。
 * 初始化未完成、设备故障、请求已排队/正在处理或固定零偏模式时返回 false。
 * 调用者须确保电机停机、板子静止；不自动检测比赛/整车使能状态。 */
bool ins_request_calibration(void);

void ins_task(void *argument);

#ifdef __cplusplus
}
#endif

#endif //INS_TASK_H
