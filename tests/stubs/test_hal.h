#ifndef TEST_HAL_H
#define TEST_HAL_H
#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>
#include <assert.h>
#define UNUSED(x) (void)(x)
typedef enum { HAL_OK, HAL_ERROR, HAL_BUSY, HAL_TIMEOUT } HAL_StatusTypeDef;
typedef uint32_t TickType_t;
typedef struct { uint32_t Mode; } DMA_InitTypeDef;
typedef struct { DMA_InitTypeDef Init; } DMA_HandleTypeDef;
typedef struct { uint32_t BaudRate, StopBits, WordLength, Parity; } UART_InitTypeDef;
typedef struct { UART_InitTypeDef Init; DMA_HandleTypeDef *hdmarx; uint32_t gState; } UART_HandleTypeDef;
typedef struct { uint32_t CCCR; } FDCAN_Registers;
typedef struct { FDCAN_Registers *Instance; } FDCAN_HandleTypeDef;
typedef struct { uint32_t Identifier, IdType, TxFrameType, DataLength, ErrorStateIndicator, BitRateSwitch, FDFormat, TxEventFifoControl, MessageMarker; } FDCAN_TxHeaderTypeDef;
typedef struct { uint32_t Identifier, IdType, RxFrameType, DataLength, FDFormat; } FDCAN_RxHeaderTypeDef;
#define HAL_UART_STATE_READY 0
#define DMA_CIRCULAR 1
#define UART_STOPBITS_1 1
#define UART_STOPBITS_2 2
#define UART_WORDLENGTH_9B 9
#define UART_PARITY_EVEN 2
#define UART_CLEAR_OREF 1
#define UART_CLEAR_NEF 2
#define UART_CLEAR_FEF 4
#define UART_CLEAR_PEF 8
#define UART_CLEAR_IDLEF 16
#define UART_RXDATA_FLUSH_REQUEST 1
#define HAL_UART_RXEVENT_IDLE 1
#define HAL_UART_RXEVENT_HT 2
#define HAL_UART_RXEVENT_TC 3
#define __HAL_UART_CLEAR_FLAG(h,f) ((void)(h),(void)(f))
#define __HAL_UART_SEND_REQ(h,r) ((void)(h),(void)(r))
static inline void __DMB(void) {}
extern uint32_t test_primask;
static inline uint32_t __get_PRIMASK(void) { return test_primask; }
static inline void __disable_irq(void) { test_primask = 1; }
static inline void __set_PRIMASK(uint32_t value) { test_primask = value; }
uint32_t HAL_GetTick(void);
HAL_StatusTypeDef HAL_UART_Init(UART_HandleTypeDef *);
HAL_StatusTypeDef HAL_DMA_Init(DMA_HandleTypeDef *);
HAL_StatusTypeDef HAL_UART_AbortReceive(UART_HandleTypeDef *);
HAL_StatusTypeDef HAL_UARTEx_ReceiveToIdle_DMA(UART_HandleTypeDef *, uint8_t *, uint16_t);
uint32_t HAL_UARTEx_GetRxEventType(UART_HandleTypeDef *);
HAL_StatusTypeDef HAL_UART_Transmit_DMA(UART_HandleTypeDef *, uint8_t *, uint16_t);
void Error_Handler(void);
typedef struct { uint32_t unused; } SPI_HandleTypeDef;
HAL_StatusTypeDef HAL_SPI_TransmitReceive(SPI_HandleTypeDef *,uint8_t *,uint8_t *,uint16_t,uint32_t);
_Noreturn void NVIC_SystemReset(void);
typedef void (*TaskFunction_t)(void *);
typedef unsigned UBaseType_t;
#define pdPASS 1
int xTaskCreate(TaskFunction_t,const char *,uint16_t,void *,UBaseType_t,void *);
#endif
