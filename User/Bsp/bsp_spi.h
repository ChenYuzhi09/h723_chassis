/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : bsp_spi.h
  * @brief          : The header file of bsp_spi.h 
  * @author         : GrassFan Wang
  * @date           : 2025/01/22
  * @version        : v1.0
  ******************************************************************************
  * @attention      : Pay attention to extern the functions and structure
  ******************************************************************************
  */
/* USER CODE END Header */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef BSP_SPI_H
#define BSP_SPI_H

/* Include------------------------------------------------------------------*/
#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C"
{
#endif

/* Externs ------------------------------------------------------------------*/
/* 一次完整 IMU 操作开始时清错误，首个失败后不再重复等待超时。 */
extern void    bsp_spi_transfer_begin(void);
extern bool    bsp_spi_transfer_ok(void);
/* SPI2 阻塞式收发一个字节，仅供任务或初始化调用。字节值与状态分开读取。 */
extern uint8_t bmi088_read_write_byte(uint8_t tx_data);

#ifdef __cplusplus
}
#endif

#endif
