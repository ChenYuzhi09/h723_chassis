/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : bsp_uart.c
  * @brief          : bsp uart functions 
  * @author         : GrassFan Wang
  * @date           : 2025/04/27
  * @version        : v1.0
  ******************************************************************************
  * @attention      : Pay attention to init the  bsp_usart_init functions
  ******************************************************************************
  */
/* USER CODE END Header */

#include "bsp_uart.h"
#include "usart.h"
#include "bsp_mcu.h"
#include "referee_system.h"

/* 模块职责：配置串口与循环 DMA，消费接收位置增量并交给对应设备协议解析。
 * USART1 接收裁判数据，UART7 发送 VOFA 数据。
 * HAL 接收回调处于中断上下文，协议处理不能在此阻塞等待。 */

void usart_vofa_justfloat_transmit(float send_value1, float send_value2, float send_value3)
{
    DMA_BUFFER static uint8_t tx_buf[16]; /* UART7 TX DMA */

    /* 上一包还没发完就不发：直接改缓冲区会把正在发的数据改乱，HAL 也会拒绝这次发送 */
    if (huart7.gState != HAL_UART_STATE_READY)
    {
        return;
    }

    uint8_t *send_value1_pointer, *send_value2_pointer, *send_value3_pointer;

    send_value1_pointer = (uint8_t *) &send_value1;
    send_value2_pointer = (uint8_t *) &send_value2;
    send_value3_pointer = (uint8_t *) &send_value3;

    tx_buf[0]  = *send_value1_pointer;
    tx_buf[1]  = *(send_value1_pointer + 1);
    tx_buf[2]  = *(send_value1_pointer + 2);
    tx_buf[3]  = *(send_value1_pointer + 3);
    tx_buf[4]  = *send_value2_pointer;
    tx_buf[5]  = *(send_value2_pointer + 1);
    tx_buf[6]  = *(send_value2_pointer + 2);
    tx_buf[7]  = *(send_value2_pointer + 3);
    tx_buf[8]  = *send_value3_pointer;
    tx_buf[9]  = *(send_value3_pointer + 1);
    tx_buf[10] = *(send_value3_pointer + 2);
    tx_buf[11] = *(send_value3_pointer + 3);
    tx_buf[12] = 0x00;
    tx_buf[13] = 0x00;
    tx_buf[14] = 0x80;
    tx_buf[15] = 0x7F;
    HAL_UART_Transmit_DMA(&huart7, tx_buf, sizeof(tx_buf));
}

/* 循环 DMA 的 Size 是当前写入位置，HT、TC 和 IDLE 可能报告同一位置。 */
static uint16_t referee_rx_pos;

/* 2026-11-23 清除 USART1 旧接收状态，从缓冲区起始位置接收裁判数据。 */
static HAL_StatusTypeDef referee_rx_start(void)
{
    referee_rx_pos = 0;
    referee_system_stream_reset();
    __HAL_UART_CLEAR_FLAG(&huart1, UART_CLEAR_OREF | UART_CLEAR_NEF | UART_CLEAR_FEF | UART_CLEAR_PEF
                                      | UART_CLEAR_IDLEF);
    __HAL_UART_SEND_REQ(&huart1, UART_RXDATA_FLUSH_REQUEST);
    return HAL_UARTEx_ReceiveToIdle_DMA(&huart1, &referee_system_info_multi_rx_buf[0][0],
                                       sizeof(referee_system_info_multi_rx_buf));
}

void bsp_usart_init(void)
{
    /* USART1 在 .ioc 中为 Normal，BSP 在启动接收前改为 Circular。 */
    huart1.hdmarx->Init.Mode = DMA_CIRCULAR;
    if (HAL_DMA_Init(huart1.hdmarx) != HAL_OK || referee_rx_start() != HAL_OK)
    {
        Error_Handler();
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart != &huart1)
    {
        return;
    }
    /* HAL 的错误回调在 DMA abort 完成后执行，再建立完整的接收状态。 */
    if (HAL_UART_AbortReceive(huart) != HAL_OK || referee_rx_start() != HAL_OK)
    {
        Error_Handler();
    }
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t size)
{
    const uint16_t capacity = sizeof(referee_system_info_multi_rx_buf);
    if (huart != &huart1 || size == 0U || size > capacity || size == referee_rx_pos)
    {
        return;
    }

    /* DMA IRQ 和 UART IRQ 设为同一抢占优先级，回调不会互相嵌套。 */
    uint8_t *buffer = &referee_system_info_multi_rx_buf[0][0];
    const uint16_t end = size < referee_rx_pos ? capacity : size;
    referee_system_frame_update(buffer + referee_rx_pos, end - referee_rx_pos);
    if (size < referee_rx_pos)
    {
        referee_system_frame_update(buffer, size);
    }
    referee_rx_pos = size;
}
