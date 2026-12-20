/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : bsp_tick.h
  * @brief          : The header file of bsptick.h
  * @author         : GrassFan Wang
  * @date           : 2025/01/22
  * @version        : v1.0
  ******************************************************************************
  * @attention      : delay_us 用 DWT 周期计数器，delay_ms 用 HAL_GetTick
  ******************************************************************************
  */
/* USER CODE END Header */

#ifndef BSP_TICK_H
#define BSP_TICK_H

#include "stdint.h"

#ifdef __cplusplus
extern "C"
{
#endif

/* 单调毫秒计时，允许 uint32_t 自然回绕。 */
extern uint32_t bsp_time_ms(void);
extern void     delay_us(uint32_t us);

extern void delay_ms(uint32_t ms);

extern float delay_get_dt_s(uint32_t *last_cycles);

#ifdef __cplusplus
}
#endif

#endif
