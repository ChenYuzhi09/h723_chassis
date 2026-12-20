#include <assert.h>
#include <setjmp.h>
#include <stdio.h>
#include <string.h>
#include "test_hal.h"
#include "chassis.h"
#include "remote_control.h"
#include "motor.h"
#include "bsp_can.h"
#include "can_task.h"
#include "control_task.h"
#include "fdcan.h"
FDCAN_HandleTypeDef hfdcan2;
FDCAN_HandleTypeDef hfdcan3;
ChassisInfo chassis;
volatile ChassisCalibration chassis_calibration = { .gimbal_yaw_direction = 1.0f };
FdcanTxFrame fdcan1_tx_frame, fdcan3_tx_frame;
FdcanTxFrame fdcan2_tx_frame = { .hcan = &hfdcan2 };
static unsigned chassis_frames;
static unsigned yaw_status_frames;
static unsigned yaw_motor_frames;
static float test_f32_be_decode(const uint8_t data[4])
{
  const uint32_t raw = ((uint32_t) data[0] << 24) | ((uint32_t) data[1] << 16) |
                       ((uint32_t) data[2] << 8) | (uint32_t) data[3];
  float value;
  memcpy(&value, &raw, sizeof(value));
  return value;
}
uint32_t test_primask;
static unsigned step, attempts[6][4], controls[6];
static const uint32_t times[] = {0,1,2,99,100,101};
static jmp_buf task_done;
static unsigned control_cycles;
void chassis_init(void) {}
VehicleMode chassis_update(const RemoteInfo *remote)
{
  control_cycles++;
  assert(remote->rc_lost == (step == 5));
  const VehicleMode mode = remote_is_online(remote) ?
      vehicle_mode_select(remote_get_switch(remote, 0U), remote_get_switch(remote, 1U)).vehicle_mode :
      VEHICLE_OFF;
  chassis.status.mode = mode == VEHICLE_FOLLOW_FOLDED ? CHASSIS_MODE_FOLLOW : CHASSIS_MODE_OFF;
  chassis.measure.imu_valid = step != 0U;
  chassis.measure.gimbal_yaw_valid = step != 1U;
  return mode;
}
void usart_vofa_justfloat_transmit(float target, float measure, float current)
{
  UNUSED(target);
  UNUSED(measure);
  UNUSED(current);
}

TickType_t xTaskGetTickCount(void) { return 0; }
uint32_t HAL_GetTick(void) { return times[step]; }
/* 2026-11-18 固定遥控计时，测试在线与离线两种发送结果。 */
uint32_t bsp_time_ms(void) { return 1; }
void vTaskDelayUntil(TickType_t *last, TickType_t increment)
{
  *last += increment;
  if (++step == 6) longjmp(task_done, 1);
  if (step == 1)
  {
    const uint8_t yaw[8] = { 0x03, 0xE8, 0, 0, 0, 0, 1, 0 };
    dm_yaw_motor.data.state = 1U;
    dm_yaw_motor.data.last_update_ms = bsp_time_ms();
    can1_dispatch_rx(YAW_INPUT_CAN_ID, yaw);
  }
  if (step >= 2)
  {
    /* 原地展开、原地折叠、双下、掉线。沿用已收到的有效 Yaw 输入。 */
    static const uint8_t switch_bytes[] = { 0xB9, 0xBB, 0xBA, 0xA0 };
    const uint8_t remote[8] = { 0, 0, 0, 0, 0, 0, switch_bytes[step - 2], (uint8_t) step };
    assert(can_remote_frame_receive(remote));
  }
}
HAL_StatusTypeDef user_fdcan_add_message_to_tx_fifo_q(FdcanTxFrame *frame)
{
  static const YawOutputStatus yaw_status[] = {
    YAW_OUTPUT_INPUT_OFFLINE, YAW_OUTPUT_READY, YAW_OUTPUT_READY,
    YAW_OUTPUT_READY, YAW_OUTPUT_MODE_OFF, YAW_OUTPUT_REMOTE_OFFLINE,
  };
  static const ChassisOutputStatus chassis_status[] = {
    CHASSIS_OUTPUT_IMU_INVALID, CHASSIS_OUTPUT_YAW_INVALID, CHASSIS_OUTPUT_STATIONARY,
    CHASSIS_OUTPUT_STATIONARY, CHASSIS_OUTPUT_MODE_OFF, CHASSIS_OUTPUT_REMOTE_OFFLINE,
  };
  if (frame == &fdcan1_tx_frame)
  {
    if (frame->header.Identifier == YAW_MOTOR_CAN_ID)
    {
      assert(frame->header.DataLength == FDCAN_DLC_BYTES_8);
      assert(test_f32_be_decode(&frame->data[BOARD_CAN_YAW_MOTOR_POSITION_OFFSET]) == dm_yaw_motor.data.position);
      assert(frame->data[4] == 0U && frame->data[5] == 0U && frame->data[6] == 0U && frame->data[7] == 0U);
      assert(step == 0U);
      ++yaw_motor_frames;
      return HAL_OK;
    }
    assert(frame->header.Identifier == YAW_RELOCK_CAN_ID && frame->header.DataLength == FDCAN_DLC_BYTES_8);
    assert(frame->data[BOARD_CAN_YAW_RELOCK_SEQ_OFFSET] == BOARD_CAN_YAW_RELOCK_NO_REQUEST);
    assert(step == 0U || step == 1U || step == 4U);
    assert(frame->data[BOARD_CAN_YAW_READY_OFFSET] ==
           (BOARD_CAN_YAW_READY_VALID | (step == 1U ? BOARD_CAN_YAW_READY : 0U)));
    ++yaw_status_frames;
    return HAL_OK;
  }
  if (frame == &fdcan2_tx_frame)
  {
    unsigned i = frame->header.Identifier - 1U;
    assert(i < 4);
    if (frame->data[0] == 0xFF)
    {
      for (unsigned j = 0; j < 7; j++) assert(frame->data[j] == 0xFF);
      assert(frame->data[7] == 0xFC);
      attempts[step][i]++;
      if ((step == 0 && i == 0) || (step == 4 && i == 2)) return HAL_ERROR;
    }
    else
    {
      assert(control_diagnostics.yaw_output_status == yaw_status[step]);
      static const uint8_t zero_mit[] = {0x7F,0xFF,0x7F,0xF0,0,0,0x07,0xFF};
      assert(frame->hcan == &hfdcan2 && frame->header.Identifier == 0x01U);
      if (step >= 1 && step < 4)
      {
        assert(yaw_control.status.active);
        assert(memcmp(frame->data, zero_mit, sizeof(zero_mit) - 2) == 0);
        const uint16_t torque = ((uint16_t)(frame->data[6] & 0x0F) << 8) | frame->data[7];
        assert(torque > 0x07FFU);
      }
      else
      {
        assert(!yaw_control.status.active);
        assert(memcmp(frame->data, zero_mit, sizeof(zero_mit)) == 0);
      }
      controls[step]++;
    }
    return HAL_OK;
  }
  assert(frame == &fdcan3_tx_frame);
  assert(control_diagnostics.chassis_output_status == chassis_status[step]);
  assert(control_cycles == chassis_frames + 1U);
  chassis_frames++;
  for (unsigned i = 0; i < 4; i++)
  {
    uint16_t value = step < 2 ? (uint16_t)chassis.output.wheel_current_raw[i] : 0U;
    assert(frame->data[2*i] == (uint8_t)(value >> 8));
    assert(frame->data[2*i+1] == (uint8_t)value);
  }
  return HAL_OK;
}
int main(void)
{
  for (unsigned i = 0; i < 4; i++) chassis.output.wheel_current_raw[i] = (int16_t)(1234 + i);
  memset(fdcan3_tx_frame.data, 0xAB, sizeof(fdcan3_tx_frame.data));
  dm_yaw_motor.data.position = 0.75f;
  const uint8_t online[8] = { 0, 0, 0, 0, 0, 0, 0xBF, 1 };
  assert(can_remote_frame_receive(online));
  if (setjmp(task_done) == 0) control_task(NULL);
  assert(yaw_status_frames == 3U && yaw_motor_frames == 1U);
  #if 0 /* 保留示例使能重试的原测试，示例恢复时再启用。 */
  for (unsigned i = 0; i < 4; i++) assert(attempts[0][i] == 1);
  assert(attempts[1][0] == 1 && attempts[1][1] == 0);
  assert(attempts[2][0] == 0 && attempts[3][0] == 0);
  assert(attempts[4][0] == 0 && attempts[4][1] == 1 && attempts[4][2] == 1);
  assert(attempts[5][0] == 1 && attempts[5][1] == 0 && attempts[5][2] == 1);
  for (unsigned i = 0; i < 6; i++) assert(controls[i] == 4);
  #endif
  for (unsigned cycle = 0; cycle < 6; cycle++) {
    assert(controls[cycle] == 1);
    for (unsigned motor = 0; motor < 4; motor++) assert(attempts[cycle][motor] == (cycle == 0 && motor == 0 ? 1U : 0U));
  }
  assert(chassis_frames == 6);
  puts("CAN3 chassis, CAN2 outputs, Yaw feedback frames and remote loss passed"); return 0;
}
