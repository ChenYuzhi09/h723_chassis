#include <assert.h>
#include <stdio.h>
#include "test_hal.h"
#include "detect_task.h"
#include "chassis.h"
#include "ins_task.h"
#include "remote_control.h"
#include "motor.h"
#include "bsp_adc.h"
#include "bsp_buzzer.h"
RemoteInfo remote_ctrl;
InsInfo ins_info;
ChassisInfo chassis;
DjiMotorInfo chassis_motor[4];
DmMotorInfo dm_yaw_motor;
static bool online;
TickType_t xTaskGetTickCount(void) { return 0; }
void vTaskDelayUntil(TickType_t *last, TickType_t step) { *last += step; }
float user_adc_voltage_update(void) { return 24.0f; }
void bsp_buzzer_set_frequency(uint16_t frequency_hz) { UNUSED(frequency_hz); }
void remote_message_monitor(RemoteInfo *rc) { UNUSED(rc); }
void remote_snapshot(const RemoteInfo *source, RemoteInfo *snapshot) { *snapshot = *source; }
void remote_chassis_snapshot(RemoteInfo *snapshot) { *snapshot = remote_ctrl; }
bool remote_is_online(const RemoteInfo *rc) { UNUSED(rc); return online; }
bool dji_motor_is_online(const DjiMotorInfo *m) { return m->data.last_update_ms != 0; }
bool dm_motor_is_online(const DmMotorInfo *m) { return m->data.last_update_ms != 0; }
int main(void)
{
  chassis.output.wheel_current_raw[0] = 1234;
  detect_update();
  assert(!detect_info.status.remote_online && !detect_info.status.imu_valid);
  assert(!detect_info.status.yaw_motor_online);
  for (unsigned i = 0; i < 4; i++)
    assert(!detect_info.status.chassis_motor_online[i]);
  online = true;
  ins_info.valid = true;
  chassis_motor[1].data.last_update_ms = 1;
  dm_yaw_motor.data.last_update_ms = 1;
  detect_update();
  assert(detect_info.status.remote_online && detect_info.status.imu_valid);
  assert(detect_info.status.chassis_motor_online[1] && detect_info.status.yaw_motor_online);
  online = false;
  ins_info.valid = false;
  chassis_motor[1].data.last_update_ms = 0;
  dm_yaw_motor.data.last_update_ms = 0;
  detect_update();
  assert(!detect_info.status.remote_online && !detect_info.status.imu_valid);
  assert(!detect_info.status.chassis_motor_online[1] && !detect_info.status.yaw_motor_online);
  assert(chassis.output.wheel_current_raw[0] == 1234);
  puts("diagnostic flags update without changing outputs");
  return 0;
}
