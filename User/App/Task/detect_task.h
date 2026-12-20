/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : detect_task.h
  * @brief          : Detect task
  * @author         : GrassFan Wang
  * @date           : 2025/01/22
  * @version        : v1.0
  ******************************************************************************
  * @attention      : None
  ******************************************************************************
  */
/* USER CODE END Header */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef DETECT_TASK_H
#define DETECT_TASK_H

/* Includes ------------------------------------------------------------------*/
#include "stdbool.h"

#ifdef __cplusplus
extern "C"
{
#endif

/* 仅供调试观察，不参与控制、清零输出或电机使能。 */
typedef struct
{
    struct
    {
        bool remote_online; /* 当前选用遥控源的在线状态。 */
        bool chassis_motor_online[4]; /* 四轮反馈在线状态，顺序与 chassis_motor 一致。 */
        bool yaw_motor_online; /* Yaw 电机反馈在线。 */
        bool imu_valid; /* 底盘惯导有效状态。 */
    } status;
    struct
    {
        float voltage_v; /* H723 电源输入端的 6S 总电压，单位 V。 */
        bool low; /* 当前低压报警状态。 */
    } battery;
} DetectInfo;

extern volatile DetectInfo detect_info;
void                       detect_update(void);
void                       detect_task(void *argument);

#ifdef __cplusplus
}
#endif

#endif //DETECT_TASK_H
