/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : bsp_mcu.c
  * @brief          : MCU peripheral initialization functions
  * @author         : GrassFan Wang
  * @date           : 2025/01/22
  * @version        : v1.0
  ******************************************************************************
  * @attention      : none
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "bsp_mcu.h"
#include "bsp_gpio.h"
#include "bsp_can.h"
#include "bsp_pwm.h"
#include "bsp_buzzer.h"
#include "bsp_uart.h"
#include "bsp_adc.h"
#include "bmi088.h"
#include "usb_device.h"

/* 模块职责：组织当前模板的板级启动顺序，并初始化固定的 BMI088 设备。
 * 由 app_start 在创建业务任务前调用；新增设备或换板时核对本文件的初始化清单。 */

/**
  * @brief Initializes the MCU.
  */
void mcu_init(void)
{
    /* ----------------------- BSP Init ----------------------- */
    bsp_pwm_init();
    bsp_buzzer_init();
    bsp_gpio_init();
    bsp_fdcan_init();
    bsp_usart_init();
    bsp_adc_init();

    /* ----------------------- Device Init ----------------------- */
    bmi088_init();
}
//------------------------------------------------------------------------------
