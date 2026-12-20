/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : bsp_mcu.h
  * @brief          : MCU peripheral initialization functions
  * @author         : GrassFan Wang
  * @date           : 2025/01/22
  * @version        : v1.0
  ******************************************************************************
  * @attention      : none
  ******************************************************************************
  */
/* USER CODE END Header */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef BSP_MCU_H
#define BSP_MCU_H

/* Includes ------------------------------------------------------------------*/
#include "stdint.h"

#ifdef __cplusplus
extern "C"
{
#endif

/**
  * @brief 放 DMA 缓冲区：凡是交给 DMA 收发的数组都要加。
  * @note  DMA1/DMA2 访问不到默认放变量的 DTCM，不加的话编译照样通过，运行时却收不到数据。
  *        加了以后放进 AXI SRAM（链接脚本 dm_mc02.ld 的 .dma_buf 段，MPU 已设为不缓存）。
  *        该段上电不清零，缓冲区不能依赖初始值。32 字节对齐是 Cache 行大小。
  */
#define DMA_BUFFER __attribute__((section(".dma_buf"), aligned(32)))

/* Exported functions prototypes ---------------------------------------------*/
/**
  * @brief Initializes the MCU.
  */
extern void mcu_init(void);

#ifdef __cplusplus
}
#endif

#endif //BSP_MCU_H
