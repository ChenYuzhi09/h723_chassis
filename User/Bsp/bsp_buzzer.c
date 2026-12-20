#include "bsp_buzzer.h"
#include "main.h"
#include <stdbool.h>

#define BUZZER_COUNTER_HZ 1000000U
#define BUZZER_DEFAULT_HZ 4000U

static TIM_HandleTypeDef buzzer_timer;
static bool              buzzer_ready;

/* 2026-12-13 初始化 DM-MC-Board02 的 PB15 / TIM12_CH2，启动时静音。 */
void bsp_buzzer_init(void)
{
    __HAL_RCC_TIM12_CLK_ENABLE();
    buzzer_timer.Instance = TIM12;
    /* 当前 APB1 分频为 2，定时器时钟为 PCLK1 的两倍。 */
    buzzer_timer.Init.Prescaler         = (HAL_RCC_GetPCLK1Freq() * 2U) / BUZZER_COUNTER_HZ - 1U;
    buzzer_timer.Init.Period            = BUZZER_COUNTER_HZ / BUZZER_DEFAULT_HZ - 1U;
    buzzer_timer.Init.CounterMode       = TIM_COUNTERMODE_UP;
    buzzer_timer.Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;
    buzzer_timer.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;

    const TIM_OC_InitTypeDef channel = {
        .OCMode     = TIM_OCMODE_PWM1,
        .Pulse      = 0U,
        .OCPolarity = TIM_OCPOLARITY_HIGH,
        .OCFastMode = TIM_OCFAST_DISABLE,
    };
    if (HAL_TIM_PWM_Init(&buzzer_timer) != HAL_OK || HAL_TIM_PWM_ConfigChannel(&buzzer_timer, &channel, TIM_CHANNEL_2) != HAL_OK || HAL_TIM_PWM_Start(&buzzer_timer, TIM_CHANNEL_2) != HAL_OK)
    {
        return;
    }

    __HAL_RCC_GPIOB_CLK_ENABLE();
    GPIO_InitTypeDef pin = {
        .Pin       = GPIO_PIN_15,
        .Mode      = GPIO_MODE_AF_PP,
        .Pull      = GPIO_NOPULL,
        .Speed     = GPIO_SPEED_FREQ_LOW,
        .Alternate = GPIO_AF2_TIM12,
    };
    HAL_GPIO_Init(GPIOB, &pin);
    buzzer_ready = true;
}

/* 2026-12-13 用 PWM（脉宽调制）设置蜂鸣器音高，传入 0 Hz 时静音。 */
void bsp_buzzer_set_frequency(uint16_t frequency_hz)
{
    if (!buzzer_ready)
    {
        return;
    }

    uint32_t compare = 0U;
    if (frequency_hz >= 16U)
    {
        /* 16 位计数器在 1 MHz 下最低支持整数 16 Hz。 */
        const uint32_t period_ticks = BUZZER_COUNTER_HZ / frequency_hz;
        __HAL_TIM_SET_AUTORELOAD(&buzzer_timer, period_ticks - 1U);
        compare = period_ticks / 2U;
    }
    __HAL_TIM_SET_COMPARE(&buzzer_timer, TIM_CHANNEL_2, compare);
}
