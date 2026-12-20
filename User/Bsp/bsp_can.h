/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : bsp_can.h
  * @brief          : The header file of bsp_can.c 
  * @author         : GrassFan Wang
  * @date           : 2025/01/22
  * @version        : v1.0
  ******************************************************************************
  * @attention      : Pay attention to extern the functions and structure
  ******************************************************************************
  */
/* USER CODE END Header */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef BSP_CAN_H
#define BSP_CAN_H

/* Includes ------------------------------------------------------------------*/
#include "stm32h7xx.h"

#ifdef __cplusplus
extern "C"
{
#endif

/**
 * @brief The structure that contains the Information of FDCAN Transmit.
 */
typedef struct
{
    FDCAN_HandleTypeDef  *hcan;
    FDCAN_TxHeaderTypeDef header;
    uint8_t               data[64]; /*!< CAN FD 一帧最多 64 字节；Classic 只用前 8 个 */
} FdcanTxFrame;

/**
 * @brief The structure that contains the Information of FDCAN Receive.
 */
typedef struct
{
    FDCAN_HandleTypeDef  *hcan;
    FDCAN_RxHeaderTypeDef header;
    uint8_t               data[64]; /*!< 保留完整 FD 帧容量：HAL 先拷贝数据，之后应用才校验帧格式和长度 */
} FdcanRxFrame;

/* 每路从上电开始累计，uint32_t 自然回绕；仅用于调试观察。
 * tx_queued 只表示 HAL 入队成功，不代表发送完成或得到对端确认。
 * rx_frames 为成功出 FIFO 的帧，rx_rejected 为接收路径格式或路由校验拒绝数；
 * FIFO 丢失为中断事件数，不是精确丢帧数。跨字段读取不是原子快照。
 * TX 字段由提交报文的任务写入，RX/错误字段由对应控制器中断写入。 */
typedef struct
{
    uint32_t tx_queued;           /*!< 成功加入 HAL 发送队列的次数。 */
    uint32_t tx_failed;           /*!< 加入发送队列失败的次数。 */
    uint32_t rx_frames;           /*!< 成功读出接收 FIFO 的帧数。 */
    uint32_t rx_rejected;         /*!< 接收路径拒绝的格式或路由不符帧数。 */
    uint32_t rx_read_failed;      /*!< HAL 读取接收 FIFO 失败次数。 */
    uint32_t rx_fifo_loss_events; /*!< 接收 FIFO 丢失事件数，不是精确丢帧数。 */
    uint32_t bus_off_events;      /*!< 控制器进入总线关闭状态的事件数。 */
} FdcanDiagnostics;

/* Externs ------------------------------------------------------------------*/
extern volatile FdcanDiagnostics fdcan_diagnostics[3]; /* 下标 0/1/2 对应 CAN1/2/3。 */
extern FdcanTxFrame      fdcan1_tx_frame;
extern FdcanTxFrame      fdcan2_tx_frame;
extern FdcanTxFrame      fdcan3_tx_frame;
/* 复制报文到控制器发送队列。HAL_OK 表示入队成功。 */
extern HAL_StatusTypeDef user_fdcan_add_message_to_tx_fifo_q(FdcanTxFrame *fdcan_tx_frame);
extern void              bsp_fdcan_init(void);

#ifdef __cplusplus
}
#endif

#endif
