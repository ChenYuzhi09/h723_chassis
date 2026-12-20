#ifndef TEST_FDCAN_H
#define TEST_FDCAN_H
#include "test_hal.h"
extern FDCAN_HandleTypeDef hfdcan1,hfdcan2,hfdcan3;
typedef struct { uint32_t IdType,FilterIndex,FilterType,FilterConfig,FilterID1,FilterID2; } FDCAN_FilterTypeDef;
#define FDCAN_BRS_OFF 1
#define FDCAN_BRS_ON 2
#define FDCAN_CCCR_INIT 4
#define FDCAN_CLASSIC_CAN 8
#define FDCAN_DATA_FRAME 16
#define FDCAN_ESI_ACTIVE 32
#define FDCAN_FD_CAN 64
#define FDCAN_FILTER_MASK 128
#define FDCAN_FILTER_REMOTE 256
#define FDCAN_FILTER_TO_RXFIFO0 512
#define FDCAN_FILTER_TO_RXFIFO1 1024
#define FDCAN_IT_BUS_OFF 2048
#define FDCAN_IT_RX_FIFO0_NEW_MESSAGE 4096
#define FDCAN_IT_RX_FIFO1_NEW_MESSAGE 8192
#define FDCAN_IT_RX_FIFO0_MESSAGE_LOST 65536
#define FDCAN_IT_RX_FIFO1_MESSAGE_LOST 131072
#define FDCAN_NO_TX_EVENTS 16384
#define FDCAN_REJECT 32768
#define FDCAN_STANDARD_ID 0
#define FDCAN_DLC_BYTES_8 8
#define FDCAN_RX_FIFO0 0
#define FDCAN_RX_FIFO1 1
#define CLEAR_BIT(reg,bit) ((reg) &= ~(bit))
HAL_StatusTypeDef HAL_FDCAN_ConfigFilter(FDCAN_HandleTypeDef *,FDCAN_FilterTypeDef *);
HAL_StatusTypeDef HAL_FDCAN_ConfigGlobalFilter(FDCAN_HandleTypeDef *,uint32_t,uint32_t,uint32_t,uint32_t);
HAL_StatusTypeDef HAL_FDCAN_ActivateNotification(FDCAN_HandleTypeDef *,uint32_t,uint32_t);
HAL_StatusTypeDef HAL_FDCAN_Start(FDCAN_HandleTypeDef *);
HAL_StatusTypeDef HAL_FDCAN_EnableTxDelayCompensation(FDCAN_HandleTypeDef *);
HAL_StatusTypeDef HAL_FDCAN_ConfigTxDelayCompensation(FDCAN_HandleTypeDef *,uint32_t,uint32_t);
HAL_StatusTypeDef HAL_FDCAN_AddMessageToTxFifoQ(FDCAN_HandleTypeDef *,const FDCAN_TxHeaderTypeDef *,const uint8_t *);
uint32_t HAL_FDCAN_GetRxFifoFillLevel(FDCAN_HandleTypeDef *,uint32_t);
HAL_StatusTypeDef HAL_FDCAN_GetRxMessage(FDCAN_HandleTypeDef *,uint32_t,FDCAN_RxHeaderTypeDef *,uint8_t *);
#endif
