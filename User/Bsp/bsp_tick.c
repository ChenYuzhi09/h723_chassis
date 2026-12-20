/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : bsp_tick.c
  * @brief          : HAL delay functions
  * @author         : Yan Yuanbin
  * @date           : 2025/01/22
  * @version        : v1.0
  ******************************************************************************
  * @attention      : 微秒计时用 DWT 周期计数器（CYCCNT），和 HAL 时基用哪个定时器无关。
  *                   以前读 TIM2->CNT：时基换成 TIM6 后就读不到了，而且先读 ms 再读 CNT，
  *                   中间溢出一次就会差 1 ms。
  ******************************************************************************
  */
/* USER CODE END Header */

/* Include------------------------------------------------------------------*/
#include "bsp_tick.h"
#include "stm32h7xx_hal.h"

/**
  * @brief  打开 DWT 周期计数器（调试器没连时默认是关的）
  * @note   Cortex-M7 的 DWT 有软件锁，要先往 LAR 写解锁值
  */
uint32_t bsp_time_ms(void)
{
    return HAL_GetTick();
}

static void dwt_enable(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->LAR    = 0xC5ACCE55u;
    DWT->CYCCNT = 0u;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

/**
  * @brief  microsecond delay (blocking, no task scheduling)
  * @param  us: delay microsecond，最长约 8.2 s（520 MHz 下 32 位 CYCCNT 回绕一圈）
  * @retval none
  */
void delay_us(uint32_t us)
{
    if ((DWT->CTRL & DWT_CTRL_CYCCNTENA_Msk) == 0u)
    {
        dwt_enable();
    }

    const uint32_t start  = DWT->CYCCNT;
    const uint32_t cycles = us * (SystemCoreClock / 1000000u);

    while ((DWT->CYCCNT - start) < cycles)
    {
    }
}

/**
  * @brief  millisecond delay (blocking, no task scheduling)
  * @param  ms: delay millisecond
  * @retval none
  */
void delay_ms(uint32_t ms)
{
    uint32_t now = HAL_GetTick();

    while ((HAL_GetTick() - now) < ms)
        ;
}

/**
  * @brief  两次调用之间经过的时间（秒），用 DWT 周期计数器，精度约 2 ns（一个 CPU 周期）
  * @param  last_cycles: 调用方保存的上次计数，第一次调用前置 0（第一次的返回值不要用）
  * @note   两次调用间隔不能超过 32 位计数回绕一圈（520 MHz 下约 8.2 s）
  */
float delay_get_dt_s(uint32_t *last_cycles)
{
    if ((DWT->CTRL & DWT_CTRL_CYCCNTENA_Msk) == 0u)
    {
        dwt_enable();
    }

    uint32_t now = DWT->CYCCNT;
    float    dt  = (float) (now - *last_cycles) / (float) SystemCoreClock;
    *last_cycles = now;
    return dt;
}
