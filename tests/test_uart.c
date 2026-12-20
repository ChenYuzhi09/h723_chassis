#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "usart.h"
#include "bsp_uart.h"
#include "referee_system.h"
#include "crc.h"

/* 2026-12-07 提供主机测试的裁判收包时钟。 */
uint32_t bsp_time_ms(void) { return 0U; }
static DMA_HandleTypeDef dma1;
UART_HandleTypeDef huart1 = {.hdmarx = &dma1}, huart5, huart7;
static uint16_t capacity, write_pos;
static uint8_t *buffer;
static unsigned starts, aborts;
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *, uint16_t);
void HAL_UART_ErrorCallback(UART_HandleTypeDef *);
HAL_StatusTypeDef HAL_DMA_Init(DMA_HandleTypeDef *d) { assert(d->Init.Mode == DMA_CIRCULAR); return HAL_OK; }
HAL_StatusTypeDef HAL_UART_AbortReceive(UART_HandleTypeDef *h) { assert(h == &huart1); aborts++; return HAL_OK; }
HAL_StatusTypeDef HAL_UARTEx_ReceiveToIdle_DMA(UART_HandleTypeDef *h, uint8_t *buf, uint16_t n) { assert(h == &huart1); buffer = buf; capacity = n; write_pos = 0; starts++; return HAL_OK; }
HAL_StatusTypeDef HAL_UART_Transmit_DMA(UART_HandleTypeDef *h, uint8_t *buf, uint16_t n) { UNUSED(h); UNUSED(buf); UNUSED(n); return HAL_OK; }
void Error_Handler(void) { assert(!"unexpected Error_Handler"); }
static void feed(UART_HandleTypeDef *h, const uint8_t *data, uint16_t length, bool idle)
{
  for (uint16_t j = 0; j < length; j++)
  {
    buffer[write_pos++] = data[j];
    if (write_pos == capacity/2 || write_pos == capacity)
    {
      HAL_UARTEx_RxEventCallback(h, write_pos);
      if (write_pos == capacity) write_pos = 0;
    }
  }
  if (idle) HAL_UARTEx_RxEventCallback(h, write_pos == 0 ? capacity : write_pos);
}
static uint16_t result_frame(uint8_t *frame, uint8_t winner)
{
  frame[0] = 0xA5; frame[1] = 1; frame[2] = 0; frame[3] = 0; append_crc8_check_sum(frame, 5);
  frame[5] = 2; frame[6] = 0; frame[7] = winner; append_crc16_check_sum(frame, 10); return 10;
}
int main(void)
{
  bsp_usart_init();
  assert(starts == 1 && aborts == 0);
  HAL_UART_ErrorCallback(&huart5);
  assert(starts == 1 && aborts == 0);

  uint8_t f[10]; result_frame(f, 9); feed(&huart1, f, 3, true);
  assert(referee_system_info.game_result.winner == 0);
  feed(&huart1, f+3, 7, true); assert(referee_system_info.game_result.winner == 9);
  /* 不触发 IDLE 的长突发，必须依靠 HT/TC 消费完整缓冲，跨回绕保持帧。 */
  for (unsigned k = 0; k < 100; k++) { result_frame(f, (uint8_t)k); feed(&huart1, f, 10, false); }
  HAL_UARTEx_RxEventCallback(&huart1, write_pos);
  assert(referee_system_info.game_result.winner == 99);
  result_frame(f, 100); feed(&huart1, f, 4, true); HAL_UART_ErrorCallback(&huart1);
  result_frame(f, 101); feed(&huart1, f, 10, true);
  assert(referee_system_info.game_result.winner == 101 && starts == 2 && aborts == 1);
  puts("UART circular reception and restart passed"); return 0;
}
