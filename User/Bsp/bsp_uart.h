/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : bsp_uart.h
  * @brief          : UART 接收与调试输出接口
  * @author         : GrassFan Wang
  * @date           : 2025/01/22
  * @version        : v1.0
  ******************************************************************************
  * @attention      : Pay attention to extern the functions and structure
  ******************************************************************************
  */
/* USER CODE END Header */

#ifndef BSP_UART_H
#define BSP_UART_H

#ifdef __cplusplus
extern "C"
{
#endif

/* 初始化 UART1 裁判系统循环 DMA 接收。 */
extern void bsp_usart_init(void);

/* 经 UART7 DMA 提交三个 JustFloat 通道。上一帧发送中时跳过本次。 */
extern void usart_vofa_justfloat_transmit(float send_value1, float send_value2, float send_value3);
#ifdef __cplusplus
}
#endif

#endif
