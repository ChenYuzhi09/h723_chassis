/**
  ******************************************************************************
  * @file           : control_task.h
  * @brief          : Control task
  * @author         : Yan Yuanbin
  * @date           : 2023/04/27
  * @version        : v1.0
  ******************************************************************************
  * @attention      : None
  ******************************************************************************
  */
/* USER CODE END Header */

#ifndef CONTROL_TASK_H
#define CONTROL_TASK_H /* 防止任务接口重复包含。 */

#ifdef __cplusplus
extern "C"
{
#endif

typedef enum
{
    CHASSIS_OUTPUT_MODE_OFF,       /* 整车模式不请求底盘运动。 */
    CHASSIS_OUTPUT_STATIONARY,     /* 原地档，四轮电流为零。 */
    CHASSIS_OUTPUT_REMOTE_OFFLINE, /* 遥控输入离线。 */
    CHASSIS_OUTPUT_IMU_INVALID,    /* 底盘姿态反馈无效。 */
    CHASSIS_OUTPUT_YAW_INVALID,    /* 云台相对车体的航向不可用。 */
    CHASSIS_OUTPUT_READY,          /* 正常执行底盘控制。 */
} ChassisOutputStatus;

typedef enum
{
    YAW_OUTPUT_MODE_OFF,          /* 整车模式不请求 Yaw 控制。 */
    YAW_OUTPUT_REMOTE_OFFLINE,    /* 遥控输入离线。 */
    YAW_OUTPUT_INPUT_OFFLINE,     /* 上板 Yaw 目标/反馈报文超时。 */
    YAW_OUTPUT_UPPER_DISABLED,    /* 上板未请求 Yaw 使能。 */
    YAW_OUTPUT_DIRECTION_INVALID, /* 安装方向参数不可用。 */
    YAW_OUTPUT_MOTOR_OFFLINE,     /* Yaw 电机反馈超时。 */
    YAW_OUTPUT_MOTOR_NOT_READY,   /* 电机驱动器尚未进入使能状态。 */
    YAW_OUTPUT_WAIT_RELOCK,       /* 正在等待重连锁定目标握手。 */
    YAW_OUTPUT_READY,             /* 本周期可发送正常 Yaw 力矩。 */
} YawOutputStatus;

typedef struct
{
    ChassisOutputStatus chassis_output_status; /* 本周期底盘输出放行或受限的原因。 */
    YawOutputStatus yaw_output_status; /* 本周期 Yaw 输出放行或受限的原因。 */
} ControlDiagnostics;

/* 本周期已执行的输出判断，供调试器读取。 */
extern volatile ControlDiagnostics control_diagnostics;

void control_task(void *argument);

#ifdef __cplusplus
}
#endif

#endif //CONTROL_TASK_H
