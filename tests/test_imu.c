#include <assert.h>
#include <stdio.h>
#include <string.h>
#include <setjmp.h>
#include "spi.h"
#include "bmi088.h"
#include "bsp_spi.h"
#include "quaternion.h"
/* 使用实际 INS/BMI088/温控，存储和解算器桩用于注入故障。 */
#include "../User/App/Task/ins_task.c"
SPI_HandleTypeDef hspi2;
TIM_HandleTypeDef htim3;
QuaternionInfo quaternion_info;
uint32_t test_primask;
static uint8_t accel_regs[256],gyro_regs[256];
static unsigned selected,byte_index,spi_calls,solver_calls,steps;
static uint8_t address;
static bool reading,spi_fail,expect_fault,solver_fail,missing_record;
static uint16_t heater;
static jmp_buf finished;
static unsigned load_calls,expected_solver_calls;
static const float saved_offset[3] = {0.001f, -0.002f, 0.003f};
uint32_t HAL_GetTick(void) { return steps; }
bool imu_calibration_store_load(float offset[3])
{
 load_calls++;
 if(missing_record)return false;
 memcpy(offset,saved_offset,sizeof(saved_offset));return true;
}
bool imu_calibration_store_save(const float offset[3],float temperature_c)
{
 UNUSED(offset);UNUSED(temperature_c);assert(!"unexpected calibration save");return false;
}
/* 本测试检查任务对解算结果的处理，算法数值精度由算法回归测试检查。 */
bool vqf_init(VqfInfo *f,float sample_period_s)
{
 assert(sample_period_s==0.001f);memset(f,0,sizeof(*f));f->initialized=true;f->q[0]=1;return true;
}
bool vqf_update(VqfInfo *f,const float gyro[3],const float accel[3],float dt)
{
 UNUSED(gyro);UNUSED(accel);assert(dt>0);solver_calls++;
 f->q[0]=cosf(0.1f);f->q[1]=sinf(0.1f);
 f->fault=solver_fail;f->ready=!solver_fail;return !solver_fail;
}
void vqf_reset_bias(VqfInfo *f) { UNUSED(f);assert(!"unexpected bias reset"); }
void BMI088_ACCEL_NS_L(void) { selected=1;byte_index=0; }
void BMI088_ACCEL_NS_H(void) { selected=0; }
void BMI088_GYRO_NS_L(void) { selected=2;byte_index=0; }
void BMI088_GYRO_NS_H(void) { selected=0; }
void delay_us(uint32_t n) { UNUSED(n); }
void delay_ms(uint32_t n) { UNUSED(n); }
float delay_get_dt_s(uint32_t *last) { (*last)++;return 0.001f; }
HAL_StatusTypeDef HAL_SPI_TransmitReceive(SPI_HandleTypeDef *h,uint8_t *tx,uint8_t *rx,uint16_t n,uint32_t timeout)
{
 UNUSED(h);assert(n==1 && timeout==2 && selected!=0);spi_calls++;
 if(spi_fail)return HAL_TIMEOUT;
 uint8_t *registers=selected==1?accel_regs:gyro_regs;
 *rx=0;
 if(byte_index==0) {address=*tx & 0x7F;reading=(*tx & 0x80)!=0;}
 else if(!reading) registers[address + byte_index - 1]=*tx;
 else if(byte_index >= (selected==1?2U:1U)) *rx=registers[address + byte_index - (selected==1?2U:1U)];
 byte_index++;return HAL_OK;
}
void heat_power_control(uint16_t compare) { heater=compare; }
void quaternion_ekf_init(QuaternionInfo *q,float a,float b,float c,float *d,float *e) { UNUSED(a);UNUSED(b);UNUSED(c);UNUSED(d);UNUSED(e);memset(q,0,sizeof(*q)); }
void quaternion_ekf_update(QuaternionInfo *q,float gyro[3],float accel[3],float dt) { UNUSED(gyro);UNUSED(accel);assert(dt>0);solver_calls++;q->euler_angle[1]=-0.1f;q->euler_angle[2]=0.2f;if(solver_fail)q->euler_angle[0]=NAN; }
TickType_t xTaskGetTickCount(void) { return steps; }
void vTaskDelayUntil(TickType_t *last,TickType_t interval)
{
 *last+=interval;steps++;
 if(missing_record)
 {
  assert(!ins_info.valid && !bmi088_info.offsets_init && !ins_calibration_info.saved && solver_calls==0 && heater>0);
#if IMU_CALIBRATION_ENABLE
  assert(ins_calibration_info.state==INS_CALIBRATION_IDLE);
#else
  assert(ins_calibration_info.state==INS_CALIBRATION_REQUIRED);
#endif
  if(steps==3)longjmp(finished,1);
  return;
 }
 if(expect_fault)
 {
  assert(heater==0 && !ins_info.valid && solver_calls==expected_solver_calls);
  /* 解算故障清除后也不可自动恢复；无效采样不可再次进入解算器。 */
  solver_fail=false;
  if(steps==3)longjmp(finished,1);
  return;
 }
 if(steps==1) {
  assert(ins_info.valid && heater>0 && solver_calls==1);
  assert(fabsf(ins_info.imu.euler_zyx_rad.roll_x - 0.2f) < 1e-6f);
#if INS_ALGORITHM == INS_ALGORITHM_VQF
  assert(ins_info.imu.euler_zyx_rad.pitch_y == 0.0f);
#else
  assert(ins_info.imu.euler_zyx_rad.pitch_y == -0.1f);
#endif
  assert(ins_info.imu.euler_zyx_rad.yaw_z == 0.0f);
  const float imu_angles[3] = {
      ins_info.imu.euler_zyx_rad.yaw_z,
      ins_info.imu.euler_zyx_rad.pitch_y,
      ins_info.imu.euler_zyx_rad.roll_x,
  };
  assert(ins_info.control.angle_rad.pitch == imu_angles[IMU_ANGLE_INDEX_PITCH]);
  assert(ins_info.control.angle_rad.yaw == imu_angles[IMU_ANGLE_INDEX_YAW]);
  assert(ins_info.control.angle_rad.roll == imu_angles[IMU_ANGLE_INDEX_ROLL]);
  assert(ins_info.control.angle_deg.pitch == ins_info.control.angle_rad.pitch * RADIANS_TO_DEGREES);
  assert(ins_info.control.angle_deg.yaw == ins_info.control.angle_rad.yaw * RADIANS_TO_DEGREES);
  assert(ins_info.control.angle_deg.roll == ins_info.control.angle_rad.roll * RADIANS_TO_DEGREES);
  last_yaw_deg=179.0f;
  yaw_turn_count=2;
  spi_fail=true;
 }
 else if(steps==2) {
  assert(!ins_info.valid && heater==0 && solver_calls==1);
  assert(last_yaw_deg==0.0f && yaw_turn_count==0);
  spi_fail=false;
 }
 else {assert(!ins_info.valid && heater==0 && solver_calls==1);longjmp(finished,1);}
}
static void sensors(void)
{
 memset(accel_regs,0,sizeof(accel_regs));memset(gyro_regs,0,sizeof(gyro_regs));
 accel_regs[BMI088_ACCEL_CHIP_ID]=BMI088_ACCEL_CHIP_ID_VALUE;
 gyro_regs[BMI088_GYRO_CHIP_ID]=BMI088_GYRO_CHIP_ID_VALUE;
 accel_regs[BMI088_ACCEL_XOUT_L+4]=0x30;accel_regs[BMI088_ACCEL_XOUT_L+5]=0x15;
 spi_fail=false;
}
int main(void)
{
 sensors();accel_regs[BMI088_ACCEL_CHIP_ID]=0;bmi088_init();assert(bmi088_info.init_status!=BMI088_NO_ERROR && !bmi088_info.offsets_init);
 heater=500;expect_fault=true;expected_solver_calls=0;if(setjmp(finished)==0)ins_task(NULL);
 sensors();bmi088_init();assert(bmi088_info.init_status==BMI088_NO_ERROR && !bmi088_info.offsets_init);
 assert(bmi088_info_update(&bmi088_info) && bmi088_info.data_valid);
 unsigned before=spi_calls;spi_fail=true;assert(!bmi088_info_update(&bmi088_info));
 assert(!bmi088_info.data_valid && spi_calls==before+1 && bmi088_info.init_status!=BMI088_NO_ERROR);
 spi_fail=false;before=spi_calls;assert(!bmi088_info_update(&bmi088_info) && spi_calls==before);
 sensors();bmi088_init();gyro_regs[BMI088_GYRO_CHIP_ID]=0;assert(!bmi088_info_update(&bmi088_info));
 sensors();bmi088_init();steps=0;solver_calls=0;expect_fault=false;
 if(setjmp(finished)==0)ins_task(NULL);
 sensors();bmi088_init();steps=0;solver_calls=0;solver_fail=true;expect_fault=true;expected_solver_calls=1;
 if(setjmp(finished)==0)ins_task(NULL);
 assert(ins_solver_fault_latched);
 sensors();bmi088_init();steps=0;solver_calls=0;expect_fault=false;missing_record=true;
 if(setjmp(finished)==0)ins_task(NULL);
 assert(load_calls==4);
 missing_record=false;sensors();bmi088_init();ins_task_init();
 assert(ins_calibration_info.saved && bmi088_info.offsets_init);
 assert(bmi088_info.offsets_gyro_x==saved_offset[0] && bmi088_info.offsets_gyro_y==saved_offset[1] && bmi088_info.offsets_gyro_z==saved_offset[2]);
 bmi088_info.data_valid=true;heater=500;bmi088_temp_control(70);assert(heater==0);
 heater=500;bmi088_temp_control(NAN);assert(heater==0);
 puts("IMU init/read/solver faults, missing calibration and heater shutdown passed");return 0;
}
