/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : bsp_adc.c
  * @brief          : bsp adc functions 
  * @author         : GrassFan Wang
  * @date           : 2025/01/22
  * @version        : v1.0
  ******************************************************************************
  * @attention      : Pay attention to enable the adc
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "bsp_adc.h"
#include "adc.h"
#include "bsp_mcu.h"

/**
 * @brief ADC sampling voltage array
 */
DMA_BUFFER volatile uint16_t adc_voltage_val[2]; /* ADC1 DMA */

/**
  * @brief  Configures the ADC. 
  * @param  None
  * @retval None
  */
void bsp_adc_init(void)
{
    HAL_ADCEx_Calibration_Start(&hadc1, ADC_CALIB_OFFSET, ADC_SINGLE_ENDED);
    if (HAL_ADC_Start_DMA(&hadc1, (uint32_t *) adc_voltage_val, 2) != HAL_OK)
    {
        Error_Handler();
    }
    /* 电压由任务直接读取 DMA 缓冲区，不使用半满/全满回调。
     * 两样本循环会频繁触发通知；仅关闭 HT/TC，保留 DMA 错误中断与连续采样。 */
    __HAL_DMA_DISABLE_IT(hadc1.DMA_Handle, DMA_IT_HT | DMA_IT_TC);
}
//------------------------------------------------------------------------------

/**
  * @brief  USER get current voltage. 
  * @param  None
  * @retval voltage
  */
float user_adc_voltage_update(void)
{
    float voltage;
    voltage = (adc_voltage_val[0] * 3.3f / 65535) * 11.0f;
    return voltage;
}
//------------------------------------------------------------------------------
