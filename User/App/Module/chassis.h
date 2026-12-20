/**
  ******************************************************************************
  * @file           : chassis.h
  * @brief          : Four-wheel omni chassis control
  * @author         : Yan Yuanbin
  * @date           : 2023/04/27
  * @version        : v1.0
  ******************************************************************************
  * @attention      : None
  ******************************************************************************
  */
/* USER CODE END Header */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef CHASSIS_H
#define CHASSIS_H

/* Includes ------------------------------------------------------------------*/
#include "stdint.h"
#include <stdbool.h>
#include "pid.h"
#include "remote_control.h"
#include "../../../../f407_gimbal/User/App/vehicle_mode.h"

#ifdef __cplusplus
extern "C"
{
#endif

/**
 * @brief typedef structure that contains the information of chassis control
*/

typedef enum
{
    CHASSIS_MODE_OFF,
    CHASSIS_MODE_FOLLOW,
    CHASSIS_MODE_SPIN,
} ChassisMode;

typedef enum
{
    CHASSIS_PARK_OFF,
    CHASSIS_PARK_BRAKING,
    CHASSIS_PARK_HOLDING,
} ChassisParkingState;

typedef enum
{
    WHEEL_LEFT_REAR,
    WHEEL_LEFT_FRONT,
    WHEEL_RIGHT_FRONT,
    WHEEL_RIGHT_REAR,
    WHEEL_COUNT,
} ChassisWheel;

typedef struct
{
    /* 云台方向的遥控输入经过坐标变换后，得到车体坐标目标。 */
    struct
    {
        float vx_m_s;       /*!< 运动学车体速度，前方为 +X */
        float vy_m_s;       /*!< 运动学车体速度，左方为 +Y */
        float wz_rad_s;     /*!< 俯视逆时针为正 */
        float motor_rpm[WHEEL_COUNT]; /*!< 左后、左前、右前、右后；减速器前转速 */
    } target;

    struct
    {
        float motor_rpm[WHEEL_COUNT]; /*!< CAN 原始反馈转速，与目标使用相同电机方向 */
        float speed_m_s; /*!< 四轮转速估算的平移速度大小，任一轮反馈过期时为 NaN。 */
        float wheel_angle_deg[WHEEL_COUNT]; /*!< 减速器输出轴角度。 */
        bool  motor_online[WHEEL_COUNT]; /*!< 各轮反馈是否未超时，顺序与 ChassisWheel 一致。 */
        float yaw_rad;         /*!< 底盘自身 IMU 航向角，rad。 */
        float yaw_rate_rad_s;  /*!< 底盘自身 IMU 航向角速度，rad/s。 */
        bool  imu_valid;       /*!< 底盘惯导有效且未超时。 */
        float gimbal_yaw_rad; /*!< 云台相对车体的航向角，rad，俯视逆时针为正。 */
        bool gimbal_yaw_valid; /*!< Yaw 电机位置反馈可用于计算相对航向角。 */
    } measure;

    PidInfo wheel_pid[WHEEL_COUNT]; /* 四轮速度环，按 ChassisWheel 排列。 */
    struct
    {
        ChassisMode mode; /* 四轮实际采用的关闭、跟随或小陀螺模式。 */
    } status;
    struct
    {
        float error_integral; /* 车头跟随的角差积分，单位 rad·s。 */
    } heading;
    struct
    {
        ChassisParkingState state; /* 制动至停稳后记录轮位，再保持。 */
        float wheel_angle_deg[WHEEL_COUNT]; /*!< 停稳时锁存的各轮减速器输出轴角度，°。 */
    } parking;

    struct
    {
        int16_t wheel_current_raw[WHEEL_COUNT]; /*!< 最终电调电流指令原始计数，不是 A；FDCAN3 0x200，对应 ID 0x201~0x204。 */
    } output;
} ChassisInfo;

extern ChassisInfo chassis;
/* 车头对准云台的航向控制参数；角差 rad，旋转速度输出 rad/s。 */
extern volatile PidParameter chassis_heading_param;
typedef struct
{
    float gimbal_yaw_zero_rad;    /*!< 云台对准车头时的 Yaw 电机反馈位置，rad。 */
    float gimbal_yaw_direction;   /*!< 俯视逆时针转动时：反馈增大用 +1，减小用 -1 */
    int32_t translation_offset_deg; /*!< CAN1 遥控平移偏角，俯视逆时针为正 */
} ChassisCalibration;

extern volatile ChassisCalibration chassis_calibration;

/** @brief 初始化底盘状态与四路速度 PID；由控制任务启动时调用一次。 */
void chassis_init(void);

/**
 * @brief 使用同一份遥控器快照执行一次底盘控制，不阻塞；按 1 ms 周期调用。
 * @param remote 非空遥控器快照，仅在本次调用内读取，不保存指针。
 * @note 仅由控制任务调用；CAN 任务读取 chassis.output，故障处理可清零输出。
 */
/* 返回有效遥控档位，离线时返回失能。原地档的轮电流为零，仍允许 Yaw 随动。 */
VehicleMode chassis_update(const RemoteInfo *remote);

#ifdef __cplusplus
}
#endif

#endif //CHASSIS_H
