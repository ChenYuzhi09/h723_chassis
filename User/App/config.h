/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : config.h
  * @brief          : Configuare the Robot Functions 
  * @author         : Yan Yuanbin
  * @date           : 2023/05/21
  * @version        : v1.0
  ******************************************************************************
  * @attention      : To be perfected
  ******************************************************************************
  */
/* USER CODE END Header */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef ROBOT_CONFIG_H
#define ROBOT_CONFIG_H

#include "pid.h"

typedef struct
{
    PidParameter angle; /* Yaw 角度环：输入 deg，输出 rad/s。 */
    PidParameter rate;  /* Yaw 速度环：输入 rad/s，输出 N·m。 */
} YawPidLoopDefaults;

typedef struct
{
    YawPidLoopDefaults manual; /* 手动分支上电默认值。 */
    YawPidLoopDefaults vision; /* 视觉分支上电默认值，运行时调 yaw_control。 */
} YawPidDefaults;

/* PID 上电默认参数，数值定义在 config.c。 */
#ifdef __cplusplus
extern "C" {
#endif
extern const YawPidDefaults yaw_pid_defaults;
extern const PidParameter chassis_wheel_pid_defaults;
extern const PidParameter chassis_heading_defaults;
extern const PidParameter imu_temp_pid_defaults;
#ifdef __cplusplus
}
#endif

/* 遥控配置 ---------------------------------------------------------------- */

/* 遥控协议编号；新增协议使用独立编号，并补齐接收、解码和通道映射。 */
#define REMOTE_PROTOCOL_DT7_DBUS  1U
#define REMOTE_PROTOCOL_AT9S_SBUS 2U

/* 在这里选择默认协议，也可以通过编译选项覆盖。 */
#ifndef REMOTE_CONTROL_PROTOCOL
#define REMOTE_CONTROL_PROTOCOL REMOTE_PROTOCOL_DT7_DBUS
#endif

#if REMOTE_CONTROL_PROTOCOL != REMOTE_PROTOCOL_DT7_DBUS \
    && REMOTE_CONTROL_PROTOCOL != REMOTE_PROTOCOL_AT9S_SBUS
#error "Unsupported REMOTE_CONTROL_PROTOCOL: implement the protocol before selecting it"
#endif

/* IMU 配置：每项选择一个右侧选项，改完重新编译。 */

/* 姿态解算
 * INS_ALGORITHM_VQF  使用六轴 VQF，日常默认。
 * INS_ALGORITHM_EKF  使用底盘原有 EKF，适合对比解算效果。
 */
#define INS_ALGORITHM_DEFAULT INS_ALGORITHM_VQF

/* 陀螺仪零偏
 * IMU_CALIBRATION_FLASH_CALIBRATE  首次或重新校准用。读取已有零偏，允许手动校准并保存。
 * IMU_CALIBRATION_FLASH_ONLY       校准结束后使用。只读已保存的零偏，缺少记录时姿态无效。
 * IMU_CALIBRATION_FIXED_OFFSET     使用下方填写的本板实测零偏。
 */
#define IMU_CALIBRATION_MODE_DEFAULT IMU_CALIBRATION_FLASH_CALIBRATE

/* 选项的内部编号。 */
#define INS_ALGORITHM_EKF               1U
#define INS_ALGORITHM_VQF               2U
#define IMU_CALIBRATION_FLASH_ONLY      0U
#define IMU_CALIBRATION_FLASH_CALIBRATE 1U
#define IMU_CALIBRATION_FIXED_OFFSET    2U

/* FIXED_OFFSET 使用本板静止时扣零偏前的 XYZ 均值，单位 rad/s。下列历史值需按板核对。 */
#define IMU_FIXED_GYRO_OFFSET_X_RAD_S 0.00379787781f
#define IMU_FIXED_GYRO_OFFSET_Y_RAD_S -0.00349405757f
#define IMU_FIXED_GYRO_OFFSET_Z_RAD_S 9.18259611e-05f

/* IMU：标定参数 */
/* 调试标定：原有单窗口质量门限；合格窗口均值等权平均。 */
#define IMU_CALIBRATION_SAMPLES             5000U
#define IMU_CALIBRATION_MAX_SAMPLES         15000U
#define IMU_CALIBRATION_WINDOWS             6U
#define IMU_CALIBRATION_TEMP_TOLERANCE_C    0.25f
#define IMU_CALIBRATION_TEMP_STABLE_MS      10000U
#define IMU_CALIBRATION_WARM_TIMEOUT_MS     120000U
#define IMU_CALIBRATION_SAMPLE_TIMEOUT_MS   60000U
#define IMU_CALIBRATION_MAX_GYRO_RAD_S      0.05f
#define IMU_CALIBRATION_GYRO_STD_RAD_S      0.005f
#define IMU_CALIBRATION_ACCEL_STD_M_S2      0.15f
#define IMU_CALIBRATION_ACCEL_ERROR_M_S2    1.0f

/* IMU：轴映射 */
/**
 * @brief the index of pitch angle update
 */
#define IMU_ANGLE_INDEX_PITCH 2U
/**
 * @brief the index of yaw angle update
 */
#define IMU_ANGLE_INDEX_YAW 0U
/**
 * @brief the index of roll angle update
 */
#define IMU_ANGLE_INDEX_ROLL 1U

/**
 * @brief the index of pitch gyro update
 */
#define IMU_GYRO_INDEX_PITCH 0U
/**
 * @brief the index of yaw gyro update
 */
#define IMU_GYRO_INDEX_YAW 2U
/**
 * @brief the index of roll gyro update
 */
#define IMU_GYRO_INDEX_ROLL 1U

/**
 * @brief the index of pitch accel update
 */
#define IMU_ACCEL_INDEX_PITCH 0U
/**
 * @brief the index of yaw accel update
 */
#define IMU_ACCEL_INDEX_YAW 2U
/**
 * @brief the index of roll accel update
 */
#define IMU_ACCEL_INDEX_ROLL 1U

/* 视觉与弹道配置 ---------------------------------------------------------- */
/* Vision reslove constants -------------------------------------------------*/

/**
 * @brief  Decision Marking mode
 *         0: select the minimum yaw armor
 *         1: select the minimum distance armor
 */
#define YAW_DISTANCE_DECISION 0

/**
 * @brief the half width of little armor
 */
#define LITTLE_ARMOR_HALF_WIDTH 0.07f

/**
 * @brief the half width of Large armor
 */
#define LARGE_ARMOR_HALF_WIDTH 0.1175f

/* 云台手动控制 ------------------------------------------------------------ */

/* 手动 Yaw 角度环的追差速度上限，之后再叠加上板轨迹速度。 */
#define YAW_MANUAL_CORRECTION_MAX_RAD_S 3.0f
#define YAW_INERTIA_FF_DEFAULT_KG_M2 0.0f /* 2026-12-19 按联调规格暂不启用加速度前馈，J * target_accel = 0。 */

/* 2026-12-13 台架实测等效起动力矩，使用 Yaw 控制轴的正负方向。两项填 0 可关闭。 */
#define YAW_BREAKAWAY_POSITIVE_NM 0.173f
#define YAW_BREAKAWAY_NEGATIVE_NM (-0.134f)

/* 2026-12-19 系统辨识：Yaw 速度环 10.5 Hz 二阶陷波，深度 -12 dB，Q=5，控制周期 1 ms。
 * 仅抑制高频机械模态，对 1.5 Hz 闭环峰化附近相位影响约 -1.3°。 */
#define YAW_RATE_NOTCH_ENABLE       1U
#define YAW_RATE_NOTCH_FREQ_HZ      10.5f
#define YAW_RATE_NOTCH_DEPTH_DB     (-12.0f)
#define YAW_RATE_NOTCH_Q            5.0f
#define YAW_RATE_NOTCH_SAMPLE_HZ    1000.0f

/* 通用数学、物理常量与工具宏 ----------------------------------------------- */

/* 当地重力加速度，单位 m/s²。 */
#define GRAVITY_ACCEL 9.718f

/* 旧模板的近似值，保留供原有接口使用；应用统一用下方的换算宏。 */
#define ANGLE_TO_RAD 0.01745329f

#define RAD_TO_ANGLE 57.2957732f

/**
  * @brief Euler's Number
  */
#define EULER_NUMBER 2.718281828459045f

/* 1/sqrt(2)，亦为 sin(45°)、cos(45°)。 */
#define INV_SQRT_2 0.707106781f

/* 圆周率。 */
#define PI 3.14159265358979323846f

/**
 * @brief radian system rotation degrees system , 180.f/PI
 */
#define RADIANS_TO_DEGREES 57.295779513f

/**
 * @brief degrees system rotation radian system , PI/180.f
 */
#define DEGREES_TO_RADIANS 0.01745329251f

#endif //ROBOT_CONFIG_H
