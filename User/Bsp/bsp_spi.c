/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : bsp_spi.c
  * @brief          : bsp spi functions 
  * @author         : GrassFan Wang
  * @date           : 2025/01/22
  * @version        : v1.0
  ******************************************************************************
  * @attention      : None
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "bsp_spi.h"
#include "spi.h"

/* 模块职责：为本板 BMI088 提供 SPI2 单字节交换及一次事务的错误锁存。
 * begin/ok 必须配对使用；transfer_ok 是共享状态，当前由 INS 单一所有者调用，
 * 接入其他 SPI 设备前需明确总线选择和事务互斥，不能直接并发使用。 */

/**
  * @brief returns the spi receive data after transmiting the specified data 
  * @param tx_data: the specified data
  * @retval the spi receive data
  */
static bool transfer_ok = true;

void bsp_spi_transfer_begin(void)
{
    transfer_ok = true;
}

bool bsp_spi_transfer_ok(void)
{
    return transfer_ok;
}

uint8_t bmi088_read_write_byte(uint8_t tx_data)
{
    uint8_t rx_data = 0;
    if (!transfer_ok)
    {
        return 0;
    }
    if (HAL_SPI_TransmitReceive(&hspi2, &tx_data, &rx_data, 1, 2) != HAL_OK)
    {
        transfer_ok = false;
        return 0;
    }
    return rx_data;
}
