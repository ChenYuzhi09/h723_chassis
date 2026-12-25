#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "can_task.h"
#include "../../f407_gimbal/tests/board_can_vectors.h"
#include "chassis.h"
#include "task.h"
#include "fdcan.h"
#include "motor.h"
#include "remote_control.h"
#include "bsp_can.h"
#include "referee_system.h"
static FDCAN_Registers regs[3];
/* These RX tests never start the periodic CAN task. */
ChassisInfo chassis;
volatile ChassisCalibration chassis_calibration = { .gimbal_yaw_direction = 1.0f };
/* 2026-11-18 若接收测试误启动周期发送任务，立刻报错。 */
TickType_t xTaskGetTickCount(void) { assert(0); return 0; }
/* 2026-11-18 若接收测试误进入任务等待，立刻报错。 */
void vTaskDelayUntil(TickType_t *last, TickType_t period) { assert(0); }
FDCAN_HandleTypeDef hfdcan1={&regs[0]},hfdcan2={&regs[1]},hfdcan3={&regs[2]};
static FDCAN_RxHeaderTypeDef headers[8];
static uint8_t payloads[8][64];
static unsigned read_pos,count;
static bool fail_read;
static uint32_t now;
uint32_t test_primask;
uint32_t bsp_time_ms(void) { return now; }
static uint32_t enabled_notifications[3];
static HAL_StatusTypeDef tx_status;
static unsigned tx_calls;
uint32_t HAL_GetTick(void) { return now; }
uint32_t HAL_FDCAN_GetRxFifoFillLevel(FDCAN_HandleTypeDef *h,uint32_t fifo) { UNUSED(h);UNUSED(fifo);return count-read_pos; }
HAL_StatusTypeDef HAL_FDCAN_GetRxMessage(FDCAN_HandleTypeDef *h,uint32_t fifo,FDCAN_RxHeaderTypeDef *header,uint8_t *data)
{
 UNUSED(h);UNUSED(fifo);if(fail_read)return HAL_ERROR;*header=headers[read_pos];
 memcpy(data,payloads[read_pos],header->DataLength);read_pos++;now++;return HAL_OK;
}
HAL_StatusTypeDef HAL_FDCAN_ConfigFilter(FDCAN_HandleTypeDef *h,FDCAN_FilterTypeDef *f) { UNUSED(h);UNUSED(f);return HAL_OK; }
HAL_StatusTypeDef HAL_FDCAN_ConfigGlobalFilter(FDCAN_HandleTypeDef *h,uint32_t a,uint32_t b,uint32_t c,uint32_t d) { UNUSED(h);UNUSED(a);UNUSED(b);UNUSED(c);UNUSED(d);return HAL_OK; }
HAL_StatusTypeDef HAL_FDCAN_ActivateNotification(FDCAN_HandleTypeDef *h,uint32_t a,uint32_t b) { UNUSED(b);unsigned i=h==&hfdcan1?0U:h==&hfdcan2?1U:2U;enabled_notifications[i]|=a;return HAL_OK; }
HAL_StatusTypeDef HAL_FDCAN_Start(FDCAN_HandleTypeDef *h) { UNUSED(h);return HAL_OK; }
HAL_StatusTypeDef HAL_FDCAN_EnableTxDelayCompensation(FDCAN_HandleTypeDef *h) { UNUSED(h);return HAL_OK; }
HAL_StatusTypeDef HAL_FDCAN_ConfigTxDelayCompensation(FDCAN_HandleTypeDef *h,uint32_t a,uint32_t b) { UNUSED(h);UNUSED(a);UNUSED(b);return HAL_OK; }
static uint8_t supercap_command[8];
HAL_StatusTypeDef HAL_FDCAN_AddMessageToTxFifoQ(FDCAN_HandleTypeDef *h,const FDCAN_TxHeaderTypeDef *header,const uint8_t *data)
{
 if (header->Identifier == SUPERCAP_COMMAND_CAN_ID)
 {
   assert(h == &hfdcan2 && header->DataLength == 8U && header->FDFormat == FDCAN_CLASSIC_CAN);
   memcpy(supercap_command, data, sizeof(supercap_command));
 }
 tx_calls++;
 return tx_status;
}
void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *,uint32_t);
void HAL_FDCAN_RxFifo1Callback(FDCAN_HandleTypeDef *,uint32_t);
void HAL_FDCAN_ErrorStatusCallback(FDCAN_HandleTypeDef *,uint32_t);
static void setup(uint32_t id)
{
 read_pos=0;count=6;now=100;for(unsigned i=0;i<count;i++)
 {headers[i]=(FDCAN_RxHeaderTypeDef){.Identifier=id,.IdType=FDCAN_STANDARD_ID,.RxFrameType=FDCAN_DATA_FRAME,.DataLength=8,.FDFormat=FDCAN_CLASSIC_CAN};memset(payloads[i],0,64);payloads[i][3]=(uint8_t)(10+i);}
 headers[1].DataLength=3;headers[2].IdType=1;headers[3].RxFrameType=FDCAN_DATA_FRAME+1;headers[4].DataLength=0;headers[5].DataLength=1;
}
/* 2026-12-11 验证视觉参考不会被摇杆覆盖，惯量前馈与反馈使用同一个力矩上限。 */
static void test_vision_reference(void)
{
    yaw_control_init();
    yaw_control.rate_notch.enabled = false; /* 本用例核对前馈与限幅路径，陷波由 yaw_tests 覆盖。 */
    yaw_control.vision.angle.param.limit_output = 2.0f;
    yaw_control.vision.rate.param = (PidParameter) { .kp = 1.0f, .limit_output = 3.0f };
    yaw_control.feedforward.inertia_kg_m2 = 0.0f;
    yaw_control.feedforward.breakaway_pos_nm = 0.0f;
    yaw_control.feedforward.breakaway_neg_nm = 0.0f; /* 本用例只核对前馈与限幅路径。 */
    YawInput input = {
        .enabled = true, .vision = true, .received = true, .last_update_ms = 100U,
        .target_rate_rad_s = 4.0f, .target_accel_rad_s2 = 20.0f, .joint_rate_rad_s = 0.1f,
    };
    assert(yaw_control_update(&input, true, yaw_input_state_select(&input, 100U)) == 2.0f);
    assert(yaw_control.target.rate_rad_s == 2.0f && yaw_control.output.accel_ff_nm == 0.0f);
    yaw_control.feedforward.vision_rate_gain = 0.0f;
    assert(yaw_control_update(&input, true, yaw_input_state_select(&input, 101U)) == 0.0f);
    assert(yaw_control.target.rate_rad_s == 0.0f && yaw_control.output.accel_ff_nm == 0.0f);
    yaw_control.feedforward.vision_rate_gain = 1.0f;
    yaw_control.feedforward.inertia_kg_m2 = 0.1f;
    assert(yaw_control_update(&input, true, yaw_input_state_select(&input, 102U)) == 3.0f);
    assert(yaw_control.output.pid_nm == 2.0f && yaw_control.output.accel_ff_nm == 2.0f);
    input.imu_stale = true;
    assert(yaw_control_update(&input, true, yaw_input_state_select(&input, 103U)) == 0.0f);
    assert(yaw_control.target.rate_rad_s == 0.0f && yaw_control.output.accel_ff_nm == 0.0f);
}

int main(void)
{
 setup(0x201);HAL_FDCAN_RxFifo0Callback(&hfdcan3,0);assert(read_pos==count);
 assert(chassis_motor[0].data.velocity==10 && chassis_motor[0].data.last_update_ms==101);
 assert(chassis_motor[1].data.last_update_ms==0);
 setup(0x11);HAL_FDCAN_RxFifo1Callback(&hfdcan2,0);assert(read_pos==count);
 assert(dm_yaw_motor.data.last_update_ms==101);
 setup(0x11);fail_read=true;HAL_FDCAN_RxFifo1Callback(&hfdcan2,0);
 assert(read_pos==0 && dm_yaw_motor.data.last_update_ms==101);fail_read=false;
 setup(0x201);fail_read=true;HAL_FDCAN_RxFifo0Callback(&hfdcan3,0);assert(read_pos==0 && chassis_motor[0].data.last_update_ms==101);
 fail_read=false;headers[5].DataLength=8;headers[5].Identifier=0x202;HAL_FDCAN_RxFifo0Callback(&hfdcan3,0);
 assert(read_pos==count && chassis_motor[1].data.velocity==15);
 assert(fdcan_diagnostics[2].rx_frames==12 && fdcan_diagnostics[2].rx_rejected==9);
 assert(fdcan_diagnostics[2].rx_read_failed==1);
 assert(fdcan_diagnostics[1].rx_frames==6 && fdcan_diagnostics[1].rx_rejected==5);
 assert(fdcan_diagnostics[1].rx_read_failed==1 && fdcan_diagnostics[0].rx_frames==0);

 /* A lost-message interrupt may arrive after the FIFO has already drained. */
 read_pos=count=0;
 HAL_FDCAN_RxFifo0Callback(&hfdcan1,FDCAN_IT_RX_FIFO0_MESSAGE_LOST);
 HAL_FDCAN_RxFifo1Callback(&hfdcan2,FDCAN_IT_RX_FIFO1_MESSAGE_LOST);
 HAL_FDCAN_RxFifo0Callback(&hfdcan3,FDCAN_IT_RX_FIFO0_MESSAGE_LOST);
 for(unsigned i=0;i<3;i++)assert(fdcan_diagnostics[i].rx_fifo_loss_events==1);
 HAL_FDCAN_RxFifo0Callback(&hfdcan1,FDCAN_IT_RX_FIFO1_MESSAGE_LOST);
 assert(fdcan_diagnostics[0].rx_fifo_loss_events==1);

 /* Retain 64-byte receive storage; reject FD frames before decoding wheel feedback. */
 setup(0x201);count=1;headers[0].DataLength=64;headers[0].FDFormat=FDCAN_FD_CAN;
 HAL_FDCAN_RxFifo0Callback(&hfdcan3,0);
 assert(read_pos==1 && fdcan_diagnostics[2].rx_frames==13 && fdcan_diagnostics[2].rx_rejected==10);
 setup(0x201);count=1;headers[0].FDFormat=FDCAN_FD_CAN;payloads[0][3]=90;
 HAL_FDCAN_RxFifo0Callback(&hfdcan3,0);
 assert(chassis_motor[0].data.velocity==10 && fdcan_diagnostics[2].rx_rejected==11);

 /* All four wheel IDs update only from CAN3, never CAN1 or CAN2. */
 for(unsigned i=0;i<4;i++) {
   setup(0x201+i);count=1;payloads[0][3]=(uint8_t)(21+i);
   HAL_FDCAN_RxFifo0Callback(&hfdcan3,0);
   assert(chassis_motor[i].data.velocity==(int16_t)(21+i));
   assert(chassis_motor[i].data.last_update_ms==101);
   payloads[0][3]=99;read_pos=0;now=200;
   HAL_FDCAN_RxFifo0Callback(&hfdcan1,0);
   read_pos=0;now=300;HAL_FDCAN_RxFifo1Callback(&hfdcan2,0);
   assert(chassis_motor[i].data.velocity==(int16_t)(21+i));
   assert(chassis_motor[i].data.last_update_ms==101);
 }
 assert(fdcan3_tx_frame.hcan==&hfdcan3 && fdcan3_tx_frame.header.Identifier==0x200);
 assert(fdcan3_tx_frame.header.IdType==FDCAN_STANDARD_ID && fdcan3_tx_frame.header.TxFrameType==FDCAN_DATA_FRAME);
 assert(fdcan3_tx_frame.header.DataLength==FDCAN_DLC_BYTES_8);
 assert(fdcan3_tx_frame.header.FDFormat==FDCAN_CLASSIC_CAN && fdcan3_tx_frame.header.BitRateSwitch==FDCAN_BRS_OFF);

 FdcanTxFrame *frames[]={&fdcan1_tx_frame,&fdcan2_tx_frame,&fdcan3_tx_frame};
 const HAL_StatusTypeDef statuses[]={HAL_OK,HAL_ERROR,HAL_BUSY,HAL_TIMEOUT};
 for(unsigned i=0;i<3;i++){
   memset(frames[i]->data,0xA7,sizeof(frames[i]->data));
   for(unsigned j=0;j<4;j++){
     tx_status=statuses[j];assert(user_fdcan_add_message_to_tx_fifo_q(frames[i])==tx_status);
     for(unsigned k=0;k<sizeof(frames[i]->data);k++)assert(frames[i]->data[k]==0xA7);
   }
   assert(fdcan_diagnostics[i].tx_queued==1 && fdcan_diagnostics[i].tx_failed==3);
 }
 assert(tx_calls==12);
 fdcan_diagnostics[0].tx_failed=UINT32_MAX;tx_status=HAL_ERROR;
 assert(user_fdcan_add_message_to_tx_fifo_q(frames[0])==HAL_ERROR && fdcan_diagnostics[0].tx_failed==0);

 for(unsigned i=0;i<3;i++){
   FDCAN_HandleTypeDef *h=frames[i]->hcan;h->Instance->CCCR=FDCAN_CCCR_INIT|0x80;
   HAL_FDCAN_ErrorStatusCallback(h,0);
   assert(h->Instance->CCCR==(FDCAN_CCCR_INIT|0x80) && fdcan_diagnostics[i].bus_off_events==0);
   HAL_FDCAN_ErrorStatusCallback(h,FDCAN_IT_BUS_OFF);
   assert(h->Instance->CCCR==0x80 && fdcan_diagnostics[i].bus_off_events==1);
 }
 bsp_fdcan_init();
 for(unsigned i=0;i<3;i++)assert((enabled_notifications[i]&FDCAN_IT_BUS_OFF)!=0 && fdcan_diagnostics[i].bus_off_events==1);
 assert((enabled_notifications[0]&(FDCAN_IT_RX_FIFO0_NEW_MESSAGE|FDCAN_IT_RX_FIFO0_MESSAGE_LOST))==(FDCAN_IT_RX_FIFO0_NEW_MESSAGE|FDCAN_IT_RX_FIFO0_MESSAGE_LOST));
 assert((enabled_notifications[1]&(FDCAN_IT_RX_FIFO1_NEW_MESSAGE|FDCAN_IT_RX_FIFO1_MESSAGE_LOST))==(FDCAN_IT_RX_FIFO1_NEW_MESSAGE|FDCAN_IT_RX_FIFO1_MESSAGE_LOST));
 assert((enabled_notifications[2]&(FDCAN_IT_RX_FIFO0_NEW_MESSAGE|FDCAN_IT_RX_FIFO0_MESSAGE_LOST))==(FDCAN_IT_RX_FIFO0_NEW_MESSAGE|FDCAN_IT_RX_FIFO0_MESSAGE_LOST));



 /* The golden gimbal command is routed only by CAN1, with strict frame checks. */
 setup(0x310U);count=1;
 memcpy(payloads[0],board_can_remote_sample,sizeof(board_can_remote_sample));
 HAL_FDCAN_RxFifo0Callback(&hfdcan3,0);
 assert(!chassis_remote_ctrl.received_frame);
 read_pos=0;HAL_FDCAN_RxFifo1Callback(&hfdcan2,0);
 assert(!chassis_remote_ctrl.received_frame);
 read_pos=0;headers[0].FDFormat=FDCAN_FD_CAN;
 HAL_FDCAN_RxFifo0Callback(&hfdcan1,0);assert(!chassis_remote_ctrl.received_frame);
 assert(can1_remote_raw[0]==0 && can1_remote_raw[6]==0);
 read_pos=0;headers[0].FDFormat=FDCAN_CLASSIC_CAN;
 HAL_FDCAN_RxFifo0Callback(&hfdcan1,0);
 assert(chassis_remote_ctrl.received_frame && chassis_remote_ctrl.dt7_rc.ch[3]==660);
 for (size_t i = 0; i < sizeof(board_can_remote_sample); ++i)
 {
   assert(can1_remote_raw[i] == board_can_remote_sample[i]);
 }
 uint32_t sampled_ms=chassis_remote_ctrl.last_update_ms;
 read_pos=0;HAL_FDCAN_RxFifo0Callback(&hfdcan1,0);
 assert(chassis_remote_ctrl.last_update_ms==sampled_ms);
 payloads[0][6]=0x3F;payloads[0][7]=2;read_pos=0;
 HAL_FDCAN_RxFifo0Callback(&hfdcan1,0);
 assert(can1_remote_raw[6]==0x3F && can1_remote_raw[7]==2);
 assert(chassis_remote_ctrl.last_update_ms==sampled_ms && chassis_remote_ctrl.dt7_rc.ch[3]==660);
 /* 0x312 周期发布就绪状态，重锁请求可以提前发送。 */
 memset(fdcan1_tx_frame.data, 0, sizeof(fdcan1_tx_frame.data));
 tx_status = HAL_OK;
 const unsigned before_relock_tx = tx_calls;
 can_send_yaw_status(0U, false);
 assert(tx_calls == before_relock_tx + 1U);
 now += BOARD_CAN_YAW_READY_PERIOD_MS - 1U;
 can_send_yaw_status(0U, false);
 assert(tx_calls == before_relock_tx + 1U);
 ++now;
 can_send_yaw_status(0U, false);
 assert(tx_calls == before_relock_tx + 2U);
 can_send_yaw_status(7U, false);
 assert(tx_calls == before_relock_tx + 3U);
 assert(fdcan1_tx_frame.header.Identifier == 0x312U);
 assert(fdcan1_tx_frame.header.DataLength == FDCAN_DLC_BYTES_8);
 uint8_t expected_relock[BOARD_CAN_FRAME_SIZE];
 memcpy(expected_relock, board_can_relock_sample, sizeof(expected_relock));
 expected_relock[BOARD_CAN_YAW_READY_OFFSET] = BOARD_CAN_YAW_READY_VALID;
 assert(memcmp(fdcan1_tx_frame.data, expected_relock, sizeof(expected_relock)) == 0);

 /* 超电与 Yaw 共用 CAN2，坏反馈不能延长在线状态。 */
 setup(SUPERCAP_FEEDBACK_CAN_ID);count=1;now=1000U;
 const uint8_t feedback[8] = {1, 0, 0x30, 0x39, 78, 42, 0, 0};
 memcpy(payloads[0], feedback, sizeof(feedback));
 HAL_FDCAN_RxFifo0Callback(&hfdcan1,0);
 SupercapRxStatus cap;
 can_supercap_status_snapshot(&cap);
 assert(!cap.received && cap.frame_count == 0U);
 read_pos=0;
 HAL_FDCAN_RxFifo0Callback(&hfdcan3,0);
 can_supercap_status_snapshot(&cap);
 assert(!cap.received && cap.frame_count == 0U);
 read_pos=0;
 HAL_FDCAN_RxFifo1Callback(&hfdcan2,0);
 can_supercap_status_snapshot(&cap);
 assert(cap.online && cap.feedback.dcdc_enabled && fabsf(cap.feedback.chassis_power_w - 123.45f) < 0.001f);
 assert(cap.frame_count == 1U && cap.rejected_count == 0U && memcmp(cap.raw, feedback, sizeof(feedback)) == 0);
 assert(cap.feedback.cap_energy_percent == 78U && cap.feedback.buffer_energy_j == 42U);
 now = cap.last_rx_ms + 99U;
 read_pos=0;payloads[0][4]=101U;
 HAL_FDCAN_RxFifo1Callback(&hfdcan2,0);
 can_supercap_status_snapshot(&cap);
 assert(!cap.online && cap.feedback.cap_energy_percent == 78U);
 assert(cap.frame_count == 2U && cap.rejected_count == 1U && cap.raw[4] == 101U);
 read_pos=0;memset(payloads[0], 0, sizeof(feedback));
 HAL_FDCAN_RxFifo1Callback(&hfdcan2,0);
 can_supercap_status_snapshot(&cap);
 assert(cap.online && cap.frame_count == 3U && cap.rejected_count == 1U);
 assert(cap.feedback.chassis_power_w == 0.0f && cap.feedback.cap_energy_percent == 0U);
 now = cap.last_rx_ms + 100U;

 assert(supercap.dcdc_requested); /* 默认常开，无需 Watch 使能。 */
 const unsigned before_cap_tx = tx_calls;
 can_send_supercap_output();
 assert(tx_calls == before_cap_tx && !supercap.tx.queued);
 referee_system_info.robot_status.chassis_power_limit = 0x0123U;
 referee_system_info.robot_status.mains_power_chassis_output = 1U;
 referee_system_info.power_heat_data.buffer_energy = 300U;
 referee_power_rx = (RefereePowerRx){ .status_ms=now, .buffer_ms=now, .status_received=1, .buffer_received=1 };
 can_send_supercap_output();
 const uint8_t expected[8] = {1, 0x23, 255, 1, 0, 0, 0, 0};
 assert(tx_calls == before_cap_tx + 1U && memcmp(supercap_command, expected, 8) == 0);
 assert(supercap.tx.queued && supercap.tx.last_queued_ms == now && supercap.tx.power_limit_w == 0x0123U);
 assert(supercap.tx.buffer_energy_j == 255U && supercap.tx.dcdc_enable && !supercap.rx.online);
 assert(fdcan3_tx_frame.header.Identifier == 0x200U);
 now += 9U;
 can_send_supercap_output();
 assert(tx_calls == before_cap_tx + 1U);
 ++now;
 can_send_supercap_output();
 assert(tx_calls == before_cap_tx + 2U && supercap_command[3] == 1U);
 assert(supercap.tx.dcdc_enable && supercap.tx.last_queued_ms == now);
 const uint32_t last_queued = now;
 now = referee_power_rx.buffer_ms + 500U;
 referee_power_rx.status_ms = now;
 tx_status = HAL_BUSY;
 can_send_supercap_output();
 assert(tx_calls == before_cap_tx + 3U && !supercap.referee_online && supercap_command[3] == 0U);
 assert(supercap.tx.dcdc_enable && supercap.tx.last_queued_ms == last_queued);
 tx_status = HAL_OK;
 now += 10U;
 can_send_supercap_output();
 assert(tx_calls == before_cap_tx + 4U && !supercap.tx.dcdc_enable && supercap.tx.last_queued_ms == now);

 test_vision_reference();

 /* 0x313 不能单独更新角度目标；两个 CAN 帧可先后任意到达。 */
 uint8_t yaw_frame[8] = {0xFB, 0x1E, 0x04, 0xC9, 0xFE, 0x0C, 0x0B, 0x00};
 uint8_t yaw_reference[8] = {0xFB, 0x1E, 0xFA, 0x24, 0x01, 0x2C, 0x08, 0x00};
 YawInput reference_input;
 now = UINT32_MAX - 3U;
 can1_dispatch_rx(YAW_INPUT_CAN_ID, yaw_frame);
 can_yaw_input_snapshot(&reference_input);
 assert(reference_input.target_rate_rad_s == 0.0f && reference_input.target_accel_rad_s2 == 0.0f);
 can1_dispatch_rx(YAW_REFERENCE_CAN_ID, yaw_reference);
 can_yaw_input_snapshot(&reference_input);
 assert(reference_input.target_deg == -12.5f && reference_input.gyro_rad_s == -0.5f);
 assert(fabsf(reference_input.target_rate_rad_s + 1.5f) < 0.0001f);
 assert(fabsf(reference_input.target_accel_rad_s2 - 3.0f) < 0.0001f);
 now += BOARD_CAN_YAW_REF_TIMEOUT_MS;
 can1_dispatch_rx(YAW_INPUT_CAN_ID, yaw_frame);
 can_yaw_input_snapshot(&reference_input);
 assert(reference_input.target_rate_rad_s == 0.0f && reference_input.target_accel_rad_s2 == 0.0f);
 yaw_reference[6] = 0x10U;
 can1_dispatch_rx(YAW_REFERENCE_CAN_ID, yaw_reference);
 can_yaw_input_snapshot(&reference_input);
 assert(reference_input.target_rate_rad_s == 0.0f);
 yaw_frame[6] = 0x13U;
 yaw_frame[1] += 1U;
 can1_dispatch_rx(YAW_INPUT_CAN_ID, yaw_frame);
 can_yaw_input_snapshot(&reference_input);
 assert(reference_input.target_rate_rad_s == 0.0f);
 yaw_frame[1] -= 1U;
 can1_dispatch_rx(YAW_INPUT_CAN_ID, yaw_frame);
 can_yaw_input_snapshot(&reference_input);
 assert(fabsf(reference_input.target_rate_rad_s + 1.5f) < 0.0001f);
 yaw_frame[6] = 0x03U;
 can1_dispatch_rx(YAW_INPUT_CAN_ID, yaw_frame);
 can_yaw_input_snapshot(&reference_input);
 assert(reference_input.target_rate_rad_s == 0.0f && reference_input.target_accel_rad_s2 == 0.0f);

 /* 手动角度、速度和加速度来自同一帧，0x311 更新反馈时继续采用最近的有效轨迹。 */
 yaw_reference[6] = BOARD_CAN_YAW_MANUAL_REFERENCE_TAG;
 yaw_reference[7] = 1U;
 yaw_frame[6] = BOARD_CAN_YAW_ACTIVE | BOARD_CAN_YAW_MANUAL_REFERENCE_TAG;
 can1_dispatch_rx(YAW_INPUT_CAN_ID, yaw_frame);
 can1_dispatch_rx(YAW_REFERENCE_CAN_ID, yaw_reference);
 ++yaw_frame[1];
 can1_dispatch_rx(YAW_INPUT_CAN_ID, yaw_frame);
 can_yaw_input_snapshot(&reference_input);
 assert(!reference_input.vision && reference_input.target_deg == -12.5f);
 assert(fabsf(reference_input.target_rate_rad_s + 1.5f) < 0.0001f);
 assert(fabsf(reference_input.target_accel_rad_s2 - 3.0f) < 0.0001f);
 yaw_control_init();
 yaw_control_update(&reference_input, true, yaw_input_state_select(&reference_input, now));
 assert(fabsf(yaw_control.target.reference_rate_rad_s + 1.5f) < 0.0001f);
 assert(yaw_control.target.correction_rate_rad_s == -YAW_MANUAL_CORRECTION_MAX_RAD_S);
 assert(fabsf(yaw_control.target.rate_rad_s + 4.5f) < 0.0001f);
 assert(fabsf(yaw_control.output.accel_ff_nm - 3.0f * YAW_INERTIA_FF_DEFAULT_KG_M2) < 0.0001f);
 reference_input.relock_hold = true;
 yaw_control_update(&reference_input, true, yaw_input_state_select(&reference_input, now));
 assert(yaw_control.output.accel_ff_nm == 0.0f);
 now += BOARD_CAN_YAW_REF_TIMEOUT_MS;
 can_yaw_input_snapshot(&reference_input);
 assert(reference_input.target_deg > -12.5f && reference_input.target_rate_rad_s == 0.0f);
 assert(reference_input.target_accel_rad_s2 == 0.0f);

 YawInput yaw = {
     .target_deg = -179.0f, .angle_deg = 179.0f, .gyro_rad_s = 0.25f,
     .enabled = true, .vision = true, .received = true, .last_update_ms = now,
 };
 yaw_control_init();
 yaw_control_update(&yaw, true, yaw_input_state_select(&yaw, now));
 assert(yaw_control.target.angle_deg == -179.0f && yaw_control.measure.angle_deg == 179.0f);
 assert(yaw_control.measure.rate_rad_s == 0.25f && yaw_control.target.error_deg == 2.0f);
 assert(yaw_control.target.rate_rad_s == yaw_control.vision.rate.target);
 yaw_control_update(&yaw, false, yaw_input_state_select(&yaw, now));
 assert(!yaw_control.status.active && yaw_control.target.rate_rad_s == 0.0f);

 /* 0x314 周期转发 Yaw 电机位置，float 高字节在前，字节 4-7 为 0。 */
 const float yaw_position = -1.25f;
 dm_yaw_motor.data.position = yaw_position;
 now = 2000U;
 const unsigned before_yaw_motor_tx = tx_calls;
 can_send_yaw_motor_data();
 assert(tx_calls == before_yaw_motor_tx + 1U);
 assert(fdcan1_tx_frame.header.Identifier == YAW_MOTOR_CAN_ID);
 assert(fdcan1_tx_frame.header.DataLength == FDCAN_DLC_BYTES_8);
 uint32_t position_bits;
 memcpy(&position_bits, &yaw_position, sizeof(position_bits));
 const uint8_t expected_yaw_motor[8] = {
     (uint8_t) (position_bits >> 24), (uint8_t) (position_bits >> 16),
     (uint8_t) (position_bits >> 8), (uint8_t) position_bits,
     0U, 0U, 0U, 0U,
 };
 assert(memcmp(fdcan1_tx_frame.data, expected_yaw_motor, sizeof(expected_yaw_motor)) == 0);
 now += 9U;
 can_send_yaw_motor_data();
 assert(tx_calls == before_yaw_motor_tx + 1U);
 ++now;
 can_send_yaw_motor_data();
 assert(tx_calls == before_yaw_motor_tx + 2U);
 puts("CAN FIFO/frame validation, per-bus diagnostics, HAL failures and bus-off recovery passed");return 0;
}
