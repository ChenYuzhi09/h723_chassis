/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : bsp_can.c
  * @brief          : bsp can functions 
  * @author         : GrassFan Wang
  * @date           : 2025/01/22
  * @version        : v1.0
  ******************************************************************************
  * @attention      : Pay attention to enable the fdcan filter
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "fdcan.h"
#include "bsp_can.h"
#include "motor.h"
#include "can_task.h"
#include <stddef.h>

/* 模块职责：初始化本板三路 FDCAN，收发硬件帧，并按当前车辆配置分发电机反馈。
 * 当前 CAN2 接 Yaw 和超电，CAN3 接底盘轮组。
 * CAN1 接收云台板底盘遥控报文；达妙示例保持原样。
 * 接收回调运行在中断上下文，发送成功仅表示入队，不表示电机已执行。 */

volatile FdcanDiagnostics fdcan_diagnostics[3];

/**
 * @brief The structure that contains the Information of FDCAN1 and FDCAN2 Receive.
 */
static FdcanRxFrame fdcan_rx_fifo0_frame;
static FdcanRxFrame fdcan_rx_fifo1_frame;

/**
 * @brief The structure that contains the Information of FDCAN1 Transmit(CLASSIC_CAN).
 */
FdcanTxFrame fdcan1_tx_frame = {
    .hcan                       = &hfdcan1,
    .header.Identifier          = 0x200, /* DJI 电机 ID 1~4 的控制帧 */
    .header.IdType              = FDCAN_STANDARD_ID,
    .header.TxFrameType         = FDCAN_DATA_FRAME,
    .header.DataLength          = 8,
    .header.ErrorStateIndicator = FDCAN_ESI_ACTIVE,
    .header.BitRateSwitch       = FDCAN_BRS_OFF,
    .header.FDFormat            = FDCAN_CLASSIC_CAN,
    .header.TxEventFifoControl  = FDCAN_NO_TX_EVENTS,
    .header.MessageMarker       = 0,
};

/**
 * @brief The structure that contains the Information of FDCAN2 Transmit(CLASSIC_CAN，与 CubeMX 里 FDCAN2 的 Classic 一致).
 */
FdcanTxFrame fdcan2_tx_frame = {
    .hcan                       = &hfdcan2,
    .header.IdType              = FDCAN_STANDARD_ID,
    .header.TxFrameType         = FDCAN_DATA_FRAME,
    .header.DataLength          = 8,
    .header.ErrorStateIndicator = FDCAN_ESI_ACTIVE,
    .header.BitRateSwitch       = FDCAN_BRS_OFF,
    .header.FDFormat            = FDCAN_CLASSIC_CAN,
    .header.TxEventFifoControl  = FDCAN_NO_TX_EVENTS,
    .header.MessageMarker       = 0,
};

/**
 * @brief CAN3 底盘轮组：经典 CAN 标准数据帧，0x200，8 字节，不使用 BRS。
 */
FdcanTxFrame fdcan3_tx_frame = {
    .hcan                       = &hfdcan3,
    .header.Identifier          = 0x200,
    .header.IdType              = FDCAN_STANDARD_ID,
    .header.TxFrameType         = FDCAN_DATA_FRAME,
    .header.DataLength          = FDCAN_DLC_BYTES_8,
    .header.ErrorStateIndicator = FDCAN_ESI_ACTIVE,
    .header.BitRateSwitch       = FDCAN_BRS_OFF,
    .header.FDFormat            = FDCAN_CLASSIC_CAN,
    .header.TxEventFifoControl  = FDCAN_NO_TX_EVENTS,
    .header.MessageMarker       = 0,
};

static volatile FdcanDiagnostics *fdcan_get_diagnostics(FDCAN_HandleTypeDef *hfdcan)
{
    if (hfdcan == &hfdcan1)
    {
        return &fdcan_diagnostics[0];
    }
    if (hfdcan == &hfdcan2)
    {
        return &fdcan_diagnostics[1];
    }
    if (hfdcan == &hfdcan3)
    {
        return &fdcan_diagnostics[2];
    }
    return NULL;
}

/**
  * @brief  Configures the FDCAN Filter.
            底盘 CAN3 的应用报文使用经典 CAN；外设能力由 .ioc 生成的初始化配置决定。
  * @param  None
  * @retval None
  */
void bsp_fdcan_init(void)
{
    FDCAN_FilterTypeDef fdcan1_filter_config;

    fdcan1_filter_config.IdType = FDCAN_STANDARD_ID; // 过滤ID类型选择 标准ID
    fdcan1_filter_config.FilterIndex = 0; //当前FDCAN过滤器编号，可以设置多个过滤器过滤不同的ID 依次类推0、1、2....
    fdcan1_filter_config.FilterType = FDCAN_FILTER_MASK; //过滤器Mask模式 关乎到下面ID1、ID2的配置
    fdcan1_filter_config.FilterConfig = FDCAN_FILTER_TO_RXFIFO0; //选择哪个FIFO区接收，根据CubeMX的配置来，FIFO1就改成FDCAN_FILTER_TO_RXFIFO1
    fdcan1_filter_config.FilterID1 = 0x00000000; // 这个都行，只要ID2配置0x00000000就不会过滤调任何ID
    fdcan1_filter_config.FilterID2 = 0x00000000; //理由如上

    HAL_FDCAN_ConfigFilter(&hfdcan1, &fdcan1_filter_config); //将上述配置到CAN1

    HAL_FDCAN_ConfigGlobalFilter(&hfdcan1, FDCAN_REJECT, FDCAN_REJECT, FDCAN_FILTER_REMOTE, FDCAN_FILTER_REMOTE); //开启CAN1的全局过滤，就是开启过滤器

    HAL_FDCAN_ActivateNotification(&hfdcan1, FDCAN_IT_RX_FIFO0_NEW_MESSAGE | FDCAN_IT_RX_FIFO0_MESSAGE_LOST, 0); //打开FIFO0区的新数据接收中断

    HAL_FDCAN_ActivateNotification(&hfdcan1, FDCAN_IT_BUS_OFF, 0); /* 掉线后自动恢复，见 HAL_FDCAN_ErrorStatusCallback */
    HAL_FDCAN_Start(&hfdcan1);         //使能CAN1

    FDCAN_FilterTypeDef fdcan2_filter_config;

    fdcan2_filter_config.IdType       = FDCAN_STANDARD_ID;
    fdcan2_filter_config.FilterIndex  = 0;
    fdcan2_filter_config.FilterType   = FDCAN_FILTER_MASK;
    fdcan2_filter_config.FilterConfig = FDCAN_FILTER_TO_RXFIFO1;
    fdcan2_filter_config.FilterID1    = 0x00000000;
    fdcan2_filter_config.FilterID2    = 0x00000000;

    HAL_FDCAN_ConfigFilter(&hfdcan2, &fdcan2_filter_config);

    HAL_FDCAN_ConfigGlobalFilter(&hfdcan2, FDCAN_REJECT, FDCAN_REJECT, FDCAN_FILTER_REMOTE, FDCAN_FILTER_REMOTE);

    HAL_FDCAN_ActivateNotification(&hfdcan2, FDCAN_IT_RX_FIFO1_NEW_MESSAGE | FDCAN_IT_RX_FIFO1_MESSAGE_LOST, 0);

    HAL_FDCAN_ActivateNotification(&hfdcan2, FDCAN_IT_BUS_OFF, 0); /* 掉线后自动恢复，见 HAL_FDCAN_ErrorStatusCallback */
    HAL_FDCAN_Start(&hfdcan2);

    FDCAN_FilterTypeDef fdcan3_filter_config;

    fdcan3_filter_config.IdType       = FDCAN_STANDARD_ID;
    fdcan3_filter_config.FilterIndex  = 0;
    fdcan3_filter_config.FilterType   = FDCAN_FILTER_MASK;
    fdcan3_filter_config.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
    fdcan3_filter_config.FilterID1    = 0x00000000;
    fdcan3_filter_config.FilterID2    = 0x00000000;

    HAL_FDCAN_ConfigFilter(&hfdcan3, &fdcan3_filter_config);

    HAL_FDCAN_ConfigGlobalFilter(&hfdcan3, FDCAN_REJECT, FDCAN_REJECT, FDCAN_FILTER_REMOTE, FDCAN_FILTER_REMOTE);

    HAL_FDCAN_ActivateNotification(&hfdcan3, FDCAN_IT_RX_FIFO0_NEW_MESSAGE | FDCAN_IT_RX_FIFO0_MESSAGE_LOST, 0);

    HAL_FDCAN_EnableTxDelayCompensation(&hfdcan3); //开启FDCAN的发送延迟补偿

    HAL_FDCAN_ConfigTxDelayCompensation(&hfdcan3, 14, 14); //设置补偿时间 参数2和参数3都为TimeSeg1的值

    HAL_FDCAN_ActivateNotification(&hfdcan3, FDCAN_IT_BUS_OFF, 0); /* 掉线后自动恢复，见 HAL_FDCAN_ErrorStatusCallback */
    HAL_FDCAN_Start(&hfdcan3);
}

/**
  * @brief  Function to transmit the FDCAN message.
  * @param  *fdcan_tx_frame :the structure that contains the Information of FDCAN
  * @retval None
  */
HAL_StatusTypeDef user_fdcan_add_message_to_tx_fifo_q(FdcanTxFrame *fdcan_tx_frame)
{
    const HAL_StatusTypeDef status = HAL_FDCAN_AddMessageToTxFifoQ(fdcan_tx_frame->hcan, &fdcan_tx_frame->header, fdcan_tx_frame->data);
    volatile FdcanDiagnostics *diagnostics = fdcan_get_diagnostics(fdcan_tx_frame->hcan); // 诊断
    if (diagnostics != NULL)
    {
        if (status == HAL_OK)
        {
            diagnostics->tx_queued++;
        }
        else
        {
            diagnostics->tx_failed++;
        }
    }
    return status;
}

/**
  * @brief  Function to converting the FDCAN2 received message to Fifo1.
	* @param  identifier: Received the identifier.
	* @param  data: Array that contains the received massage.
  * @retval None
  */
static void fdcan2_rx_fifo1_rx_handler(uint32_t *identifier, uint8_t data[8])
{
    /* CAN2 的 Yaw 电机反馈；超电报文在 FIFO1 回调中分发。 */
    dm_motor_info_update(identifier, data, &dm_yaw_motor);
}

/**
  * @brief  Function to converting the FDCAN3 received message to Fifo0.
	* @param  identifier: Received the identifier.
	* @param  data: Array that contains the received massage.
  * @retval None
  */
static void fdcan3_rx_fifo0_rx_handler(uint32_t *identifier, uint8_t data[8])
{
    dji_motor_info_update(identifier, data, &chassis_motor[0]);
    dji_motor_info_update(identifier, data, &chassis_motor[1]);
    dji_motor_info_update(identifier, data, &chassis_motor[2]);
    dji_motor_info_update(identifier, data, &chassis_motor[3]);
}

/**
  * @brief  Rx FIFO 0 callback.
  * @param  hfdcan pointer to an FDCAN_HandleTypeDef structure that contains
  *         the configuration information for the specified FDCAN.
  * @param  rx_fifo0_its indicates which Rx FIFO 0 interrupts are signaled.
  *         This parameter can be any combination of @arg FDCAN_Rx_Fifo0_Interrupts.
  * @retval None
  */
void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t rx_fifo0_its)
{
    volatile FdcanDiagnostics *diagnostics = fdcan_get_diagnostics(hfdcan);
    if (diagnostics != NULL && (rx_fifo0_its & FDCAN_IT_RX_FIFO0_MESSAGE_LOST) != 0U)
    {
        diagnostics->rx_fifo_loss_events++;
    }
    while (HAL_FDCAN_GetRxFifoFillLevel(hfdcan, FDCAN_RX_FIFO0) != 0U)
    {
        if (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &fdcan_rx_fifo0_frame.header,
                                   fdcan_rx_fifo0_frame.data)
            != HAL_OK)
        {
            if (diagnostics != NULL)
            {
                diagnostics->rx_read_failed++;
            }
            break;
        }
        if (diagnostics != NULL)
        {
            diagnostics->rx_frames++;
        }
        if (hfdcan == &hfdcan1)
        {
            if (fdcan_rx_fifo0_frame.header.IdType != FDCAN_STANDARD_ID
                || fdcan_rx_fifo0_frame.header.RxFrameType != FDCAN_DATA_FRAME
                || fdcan_rx_fifo0_frame.header.DataLength != FDCAN_DLC_BYTES_8
                || fdcan_rx_fifo0_frame.header.FDFormat != FDCAN_CLASSIC_CAN)
            {
                diagnostics->rx_rejected++;
                continue;
            }
            can1_dispatch_rx(fdcan_rx_fifo0_frame.header.Identifier,
                             fdcan_rx_fifo0_frame.data);
        }
        else if (hfdcan == &hfdcan3)
        {
            if (fdcan_rx_fifo0_frame.header.IdType != FDCAN_STANDARD_ID
                || fdcan_rx_fifo0_frame.header.RxFrameType != FDCAN_DATA_FRAME
                || fdcan_rx_fifo0_frame.header.DataLength != FDCAN_DLC_BYTES_8
                || fdcan_rx_fifo0_frame.header.FDFormat != FDCAN_CLASSIC_CAN)
            {
                diagnostics->rx_rejected++;
                continue;
            }
            fdcan3_rx_fifo0_rx_handler(&fdcan_rx_fifo0_frame.header.Identifier,
                                       fdcan_rx_fifo0_frame.data);
        }
    }
}

/**
  * @brief  Rx FIFO 1 callback.
  * @param  hfdcan pointer to an FDCAN_HandleTypeDef structure that contains
  *         the configuration information for the specified FDCAN.
  * @param  rx_fifo1_its indicates which Rx FIFO 1 interrupts are signaled.
  *         This parameter can be any combination of @arg FDCAN_Rx_Fifo1_Interrupts.
  * @retval None
  */
void HAL_FDCAN_RxFifo1Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t rx_fifo1_its)
{
    volatile FdcanDiagnostics *diagnostics = fdcan_get_diagnostics(hfdcan);
    if (diagnostics != NULL && (rx_fifo1_its & FDCAN_IT_RX_FIFO1_MESSAGE_LOST) != 0U)
    {
        diagnostics->rx_fifo_loss_events++;
    }
    while (HAL_FDCAN_GetRxFifoFillLevel(hfdcan, FDCAN_RX_FIFO1) != 0U)
    {
        if (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO1, &fdcan_rx_fifo1_frame.header,
                                   fdcan_rx_fifo1_frame.data)
            != HAL_OK)
        {
            if (diagnostics != NULL)
            {
                diagnostics->rx_read_failed++;
            }
            break;
        }
        if (diagnostics != NULL)
        {
            diagnostics->rx_frames++;
        }
        if (hfdcan != &hfdcan2 || fdcan_rx_fifo1_frame.header.IdType != FDCAN_STANDARD_ID
            || fdcan_rx_fifo1_frame.header.RxFrameType != FDCAN_DATA_FRAME
            || fdcan_rx_fifo1_frame.header.DataLength != FDCAN_DLC_BYTES_8
            || fdcan_rx_fifo1_frame.header.FDFormat != FDCAN_CLASSIC_CAN)
        {
            if (diagnostics != NULL)
            {
                diagnostics->rx_rejected++;
            }
            continue;
        }
        /* 2026-12-10 超电迁到 CAN2，与 Yaw 共用已校验的经典 CAN 接收入口。 */
        if (fdcan_rx_fifo1_frame.header.Identifier == SUPERCAP_FEEDBACK_CAN_ID)
        {
            can_supercap_feedback_receive(fdcan_rx_fifo1_frame.data);
            continue;
        }
        fdcan2_rx_fifo1_rx_handler(&fdcan_rx_fifo1_frame.header.Identifier,
                                   fdcan_rx_fifo1_frame.data);
    }
}

/**
  * @brief  FDCAN 进入 bus-off（总线短路、拔线、波特率不对导致错误计数溢出）后自动恢复。
  * @note   bus-off 时硬件把 CCCR.INIT 置 1、停止收发；清掉 INIT 后控制器等总线空闲 128×11 个隐性位再重新上线。
  *         不处理的话这一路 CAN 要到重启才恢复。
  */
void HAL_FDCAN_ErrorStatusCallback(FDCAN_HandleTypeDef *hfdcan, uint32_t error_status_its)
{
    if ((error_status_its & FDCAN_IT_BUS_OFF) != 0U)
    {
        volatile FdcanDiagnostics *diagnostics = fdcan_get_diagnostics(hfdcan);
        if (diagnostics != NULL)
        {
            diagnostics->bus_off_events++;
        }
        CLEAR_BIT(hfdcan->Instance->CCCR, FDCAN_CCCR_INIT);
    }
}
