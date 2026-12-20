/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : bsp_pwm.h
  * @brief          : The header file of bsp_pwm.h
  * @author         : GrassFan Wang
  * @date           : 2025/01/22
  * @version        : v1.0
  ******************************************************************************
  * @attention      : Pay attention to config the clock source of the advanced TIM
  ******************************************************************************
  */
/* USER CODE END Header */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef BSP_PWM_H
#define BSP_PWM_H

/* Includes ------------------------------------------------------------------*/
#include "stdint.h"
#include "tim.h"

#ifdef __cplusplus
extern "C"
{
#endif

/* Exported functions prototypes ---------------------------------------------*/
/**
  * @brief  Starts the PWM signal generation.
  */
extern void bsp_pwm_init(void);
/**
  * @brief  Set the BMI088 Heat_Power TIM Capture compare Register value.
  */
extern void heat_power_control(uint16_t compare);
/**
  * @brief  Set the TIM Capture compare Register value.
  */
extern void user_tim_set_compare(TIM_HandleTypeDef *htim, uint32_t channel, uint16_t compare);
#ifdef __cplusplus
}
#endif

#endif //BSP_PWM_H
