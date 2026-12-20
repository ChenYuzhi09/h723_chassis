/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : bsp_pwm.c
  * @brief          : bsp pwm functions 
  * @author         : Yan Yuanbin
  * @date           : 2023/04/27
  * @version        : v1.0
  ******************************************************************************
  * @attention      : Pay attention to config the clock source of the advanced TIM
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "bsp_pwm.h"
#include "tim.h"

/**
  * @brief  Starts the PWM signal generation.
  * @param  None
  * @retval None
  */
void bsp_pwm_init(void)
{
    //Heat_Power_Tim Start
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_4);
}
//------------------------------------------------------------------------------

/**
  * @brief  Set the BMI088 Heat_Power TIM Capture compare Register value.
  * @param  compare specifies the Capture compare register new value.
  * @retval None
  */
void heat_power_control(uint16_t compare)
{
    user_tim_set_compare(&htim3, TIM_CHANNEL_4, compare);
}
//------------------------------------------------------------------------------

/**
  * @brief  Set the TIM Capture compare Register value.
  * @param  htim TIM PWM handle
  * @param  channel TIM Channels to be configured
  *          This parameter can be one of the following values:
  *            @arg TIM_CHANNEL_1: TIM Channel 1 selected
  *            @arg TIM_CHANNEL_2: TIM Channel 2 selected
  *            @arg TIM_CHANNEL_3: TIM Channel 3 selected
  *            @arg TIM_CHANNEL_4: TIM Channel 4 selected
  * @param  compare specifies the Capture compare register new value.
  * @retval None
  */
void user_tim_set_compare(TIM_HandleTypeDef *htim, uint32_t channel, uint16_t compare)
{
    switch (channel)
    {
    case TIM_CHANNEL_1:
        htim->Instance->CCR1 = compare;
        break;

    case TIM_CHANNEL_2:
        htim->Instance->CCR2 = compare;
        break;

    case TIM_CHANNEL_3:
        htim->Instance->CCR3 = compare;
        break;

    case TIM_CHANNEL_4:
        htim->Instance->CCR4 = compare;
        break;

    default:
        break;
    }
}
