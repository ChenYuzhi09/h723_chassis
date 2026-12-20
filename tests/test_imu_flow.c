#include <assert.h>
#include <stdio.h>
#include <string.h>
#include <setjmp.h>
#include "spi.h"
#include "bmi088.h"
#include "bsp_spi.h"
#include "quaternion.h"
/* 迁自 VQF 专项：真实 INS/BMI088/温控与 VQF，EKF 和硬件使用桩。 */
#include "../User/App/Task/ins_task.c"
SPI_HandleTypeDef hspi2;
TIM_HandleTypeDef htim3;
QuaternionInfo quaternion_info;
uint32_t test_primask;
static uint8_t accel_regs[256],gyro_regs[256];
static unsigned selected,byte_index,spi_calls,ekf_calls,steps;
static uint8_t address;
static bool reading,spi_fail,expect_fault,solver_fail;
static uint16_t heater;
static jmp_buf finished;
void BMI088_ACCEL_NS_L(void) { selected=1;byte_index=0; }
void BMI088_ACCEL_NS_H(void) { selected=0; }
void BMI088_GYRO_NS_L(void) { selected=2;byte_index=0; }
void BMI088_GYRO_NS_H(void) { selected=0; }
void delay_us(uint32_t n) { UNUSED(n); }
void delay_ms(uint32_t n) { UNUSED(n); }
float delay_get_dt_s(uint32_t *last) { (*last)++;return solver_fail && INS_ALGORITHM==INS_ALGORITHM_VQF ? NAN : 0.001f; }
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
void quaternion_ekf_update(QuaternionInfo *q,float gyro[3],float accel[3],float dt) { UNUSED(gyro);UNUSED(accel);assert(dt>0);ekf_calls++;if(solver_fail)q->euler_angle[0]=NAN; }
static TickType_t scheduling_now, scheduling_observed;
static bool scheduling_test, thermal_test;
static unsigned thermal_calls;
#if INS_ALGORITHM == INS_ALGORITHM_VQF
static bool freefall_test;
#endif
TickType_t xTaskGetTickCount(void) { return scheduling_now; }
void vTaskDelayUntil(TickType_t *last,TickType_t interval)
{
 if(scheduling_test){*last+=interval;scheduling_observed=*last;return;}
#if INS_ALGORITHM == INS_ALGORITHM_VQF
 if(freefall_test){
   *last+=interval;steps++;
   assert(ins_info.valid && !vqf_info.fault && !ins_solver_fault_latched);
   if(steps==200){accel_regs[BMI088_ACCEL_XOUT_L+4]=0x30;accel_regs[BMI088_ACCEL_XOUT_L+5]=0x15;}
   if(steps==400)longjmp(finished,1);
   return;
 }
#endif
 if(thermal_test){
   *last+=interval;steps++;scheduling_now+=5;thermal_calls++;
   assert(heater>0 && heater!=1234);
   if(thermal_calls==2)longjmp(finished,1);
   heater=1234;steps=5;return;
 }
 *last+=interval;steps++;
 if(expect_fault) {assert(heater==0 && !ins_info.valid && ekf_calls==(INS_ALGORITHM==INS_ALGORITHM_EKF && solver_fail?1U:0U));longjmp(finished,1);}
 if(steps==1) {assert(ins_info.valid && heater>0 && ekf_calls==(INS_ALGORITHM==INS_ALGORITHM_EKF?1U:0U));spi_fail=true;}
 else if(steps==2) {assert(!ins_info.valid && heater==0 && ekf_calls==(INS_ALGORITHM==INS_ALGORITHM_EKF?1U:0U));spi_fail=false;}
 else {assert(!ins_info.valid && heater==0 && ekf_calls==(INS_ALGORITHM==INS_ALGORITHM_EKF?1U:0U));longjmp(finished,1);}
}
static void sensors(void)
{
 memset(accel_regs,0,sizeof(accel_regs));memset(gyro_regs,0,sizeof(gyro_regs));
 accel_regs[BMI088_ACCEL_CHIP_ID]=BMI088_ACCEL_CHIP_ID_VALUE;
 gyro_regs[BMI088_GYRO_CHIP_ID]=BMI088_GYRO_CHIP_ID_VALUE;
 accel_regs[BMI088_ACCEL_XOUT_L+4]=0x30;accel_regs[BMI088_ACCEL_XOUT_L+5]=0x15;
 spi_fail=false;
}

#include "mock_imu_flash.h"
uint32_t HAL_GetTick(void) { return steps; }

static void ready_sensor(void)
{
    mock_flash_reset(); sensors(); bmi088_init(); const float zero[3]={0};
    assert(imu_calibration_store_save(zero,40));
    assert(bmi088_set_gyro_offset(&bmi088_info,zero));
}

#if IMU_CALIBRATION_ENABLE
static void busy_write_request(void)
{
    assert(heater==0 && !ins_info.valid);
    ins_calibration_info.request=true;
}
#endif

static void calibration_tests(void)
{
    ready_sensor(); ins_task_init(); bmi088_info.data_valid=true; bmi088_info.temperature=40;
    bmi088_info.accel[0]=bmi088_info.accel[1]=0; bmi088_info.accel[2]=GRAVITY_ACCEL;
    const float initial_x = bmi088_info.offsets_gyro_x;
    const float initial_z = bmi088_info.offsets_gyro_z;
    const float bad[3]={0.001f,NAN,0.002f};
    assert(!bmi088_set_gyro_offset(&bmi088_info,bad));
    assert(bmi088_info.offsets_gyro_x==initial_x && bmi088_info.offsets_gyro_z==initial_z);
    assert(!bmi088_set_gyro_offset(NULL,bad)); assert(!bmi088_set_gyro_offset(&bmi088_info,NULL));
#if IMU_CALIBRATION_ENABLE
    bmi088_info.gyro[0]=0.004f; bmi088_info.gyro[1]=-0.003f; bmi088_info.gyro[2]=0.002f;
    for(unsigned i=0;i<100;i++) ins_calibration_state_update(i);
    assert(ins_calibration_info.state==INS_CALIBRATION_IDLE && bmi088_info.offsets_gyro_x==0);
    assert(ins_request_calibration()); assert(!ins_request_calibration());
    ins_calibration_state_update(100); assert(!ins_request_calibration());
    ins_calibration_state_update(100+IMU_CALIBRATION_TEMP_STABLE_MS-1); assert(ins_calibration_info.total_samples==0);
    for(unsigned i=0;i<IMU_CALIBRATION_SAMPLES*IMU_CALIBRATION_WINDOWS;i++)
    {
        if(i==100)ins_calibration_info.request=true;
#if INS_ALGORITHM == INS_ALGORITHM_VQF
        if(i==100) { vqf_info.bias[0]=0.01f; vqf_info.q[0]=0.8f; vqf_info.q[3]=0.6f; }
#endif
        ins_calibration_state_update(100+IMU_CALIBRATION_TEMP_STABLE_MS+i);
        if(i==100)assert(!ins_calibration_info.request && ins_calibration_info.window_samples==101);
        if(i+1<IMU_CALIBRATION_SAMPLES*IMU_CALIBRATION_WINDOWS) assert(bmi088_info.offsets_gyro_x==0);
    }
    assert(ins_calibration_info.state==INS_CALIBRATION_SUCCEEDED);
    assert(ins_calibration_info.total_samples==IMU_CALIBRATION_SAMPLES*IMU_CALIBRATION_WINDOWS);
    assert(fabsf(bmi088_info.offsets_gyro_x-0.004f)<1e-7f);
    assert(fabsf(bmi088_info.offsets_gyro_y+0.003f)<1e-7f);
    assert(fabsf(bmi088_info.offsets_gyro_z-0.002f)<1e-7f);
#if INS_ALGORITHM == INS_ALGORITHM_VQF
    assert(vqf_info.bias[0]==0 && !vqf_info.fault);
    assert(vqf_info.q[0]==0.8f && vqf_info.q[3]==0.6f);
#endif
    const float previous=bmi088_info.offsets_gyro_x;
    for(unsigned i=0;i<20000;i++){bmi088_info.gyro[0]=1;ins_calibration_state_update(50000+i);}
    assert(ins_calibration_info.state==INS_CALIBRATION_SUCCEEDED && bmi088_info.offsets_gyro_x==previous);
    assert(ins_request_calibration()); ins_calibration_state_update(80000); ins_calibration_state_update(90000);
    bmi088_info.temperature=39; ins_calibration_state_update(90001);
    assert(ins_calibration_info.state==INS_CALIBRATION_WARMING && ins_calibration_info.total_samples==0);
    bmi088_info.temperature=40; bmi088_info.gyro[0]=0; ins_calibration_state_update(91000);
    ins_calibration_state_update(101000); assert(ins_calibration_info.window_samples==1);
    bmi088_info.gyro[0]=1; ins_calibration_state_update(101001); assert(ins_calibration_info.window_samples==0);
    bmi088_info.gyro[0]=NAN; ins_calibration_state_update(101002); assert(ins_calibration_info.window_samples==0);
    ins_calibration_state_update(161000); assert(ins_calibration_info.state==INS_CALIBRATION_FAILED);
    assert(bmi088_info.offsets_gyro_x==previous);
    assert(ins_request_calibration()); bmi088_info.temperature=20;
    const uint32_t start=UINT32_MAX-50U; ins_calibration_state_update(start);
    ins_calibration_state_update(start+IMU_CALIBRATION_WARM_TIMEOUT_MS);
    assert(ins_calibration_info.state==INS_CALIBRATION_FAILED);
    ins_calibration_state_update(start+IMU_CALIBRATION_WARM_TIMEOUT_MS+1U);
    assert(ins_calibration_info.state==INS_CALIBRATION_FAILED && bmi088_info.offsets_gyro_x==previous);
    assert(ins_request_calibration()); bmi088_info.temperature=40; ins_calibration_state_update(500000);
    for(unsigned i=0;i<=IMU_CALIBRATION_MAX_SAMPLES;i++)
    {
        bmi088_info.gyro[0]=(i&1U)?0.01f:-0.01f;
        ins_calibration_state_update(500000+IMU_CALIBRATION_TEMP_STABLE_MS+i);
    }
    assert(ins_calibration_info.state==INS_CALIBRATION_FAILED && bmi088_info.offsets_gyro_x==previous);
    assert(ins_request_calibration()); ins_calibration_state_update(600000); bmi088_info.data_valid=false;
    ins_calibration_state_update(600001); assert(ins_calibration_info.state==INS_CALIBRATION_FAILED);
#else
    assert(ins_calibration_info.state==INS_CALIBRATION_DISABLED);
    for(unsigned i=0;i<40000;i++)
    {
        assert(!ins_request_calibration()); ins_calibration_info.request=true;
        bmi088_info.gyro[0]=1; ins_calibration_state_update(i); assert(!ins_calibration_info.request);
    }
    assert(bmi088_info.offsets_gyro_x==initial_x && ins_calibration_info.state==INS_CALIBRATION_DISABLED);
#endif
}

int main(void)
{
    scheduling_test=true;
    TickType_t wake=100;scheduling_now=100;ins_wait_next_tick(&wake);assert(scheduling_observed==101);
    wake=100;scheduling_now=110;ins_wait_next_tick(&wake);assert(scheduling_observed==111);
    wake=UINT32_MAX-1;scheduling_now=1;ins_wait_next_tick(&wake);assert(scheduling_observed==2);
    scheduling_test=false;scheduling_now=0;
    assert(!ins_request_calibration());
    sensors(); accel_regs[BMI088_ACCEL_CHIP_ID]=0; bmi088_init();
    assert(bmi088_info.init_status!=BMI088_NO_ERROR && !bmi088_info.offsets_init);
    heater=500; expect_fault=true; if(setjmp(finished)==0)ins_task(NULL);
    sensors(); bmi088_init(); assert(bmi088_info.init_status==BMI088_NO_ERROR);
    assert(!bmi088_info.offsets_init); assert(bmi088_info_update(&bmi088_info));
    ready_sensor(); assert(bmi088_info_update(&bmi088_info));
    unsigned before=spi_calls; spi_fail=true; assert(!bmi088_info_update(&bmi088_info));
    assert(!bmi088_info.data_valid && spi_calls==before+1 && bmi088_info.init_status!=BMI088_NO_ERROR);
    spi_fail=false; before=spi_calls; assert(!bmi088_info_update(&bmi088_info) && spi_calls==before);
    sensors(); bmi088_init(); gyro_regs[BMI088_GYRO_CHIP_ID]=0; assert(!bmi088_info_update(&bmi088_info));
    ready_sensor(); steps=0; ekf_calls=0; expect_fault=false; if(setjmp(finished)==0)ins_task(NULL);
    ready_sensor(); steps=0; ekf_calls=0; solver_fail=true; expect_fault=true;
    if(setjmp(finished)==0)ins_task(NULL);
    assert(!ins_request_calibration());
    bmi088_info.data_valid=true; heater=500; bmi088_temp_control(70); assert(heater==0);
    heater=500; bmi088_temp_control(NAN); assert(heater==0);
    calibration_tests();
    /* Verify the selected source with both empty and populated Flash. */
    mock_flash_reset(); sensors(); bmi088_init(); ins_task_init();
#if IMU_CALIBRATION_MODE == IMU_CALIBRATION_FIXED_OFFSET
    assert(bmi088_info.offsets_init && !ins_calibration_info.saved);
    assert(bmi088_info.offsets_gyro_x==IMU_FIXED_GYRO_OFFSET_X_RAD_S);
    assert(ins_calibration_info.state==INS_CALIBRATION_DISABLED && !ins_request_calibration());
#else
    assert(!bmi088_info.offsets_init && !ins_calibration_info.saved);
#if IMU_CALIBRATION_ENABLE
    assert(ins_calibration_info.state==INS_CALIBRATION_IDLE);
#else
    assert(ins_calibration_info.state==INS_CALIBRATION_REQUIRED && !ins_request_calibration());
#endif
#endif
    const float saved[3]={0.004f,-0.003f,0.002f};
    assert(imu_calibration_store_save(saved,40));
    sensors();bmi088_init();ins_task_init();
#if IMU_CALIBRATION_MODE == IMU_CALIBRATION_FIXED_OFFSET
    assert(!ins_calibration_info.saved && bmi088_info.offsets_init);
    assert(bmi088_info.offsets_gyro_x==IMU_FIXED_GYRO_OFFSET_X_RAD_S);
    assert(bmi088_info.offsets_gyro_y==IMU_FIXED_GYRO_OFFSET_Y_RAD_S);
    assert(bmi088_info.offsets_gyro_z==IMU_FIXED_GYRO_OFFSET_Z_RAD_S);
#else
    assert(ins_calibration_info.saved && bmi088_info.offsets_init);
    assert(bmi088_info.offsets_gyro_x==saved[0]);
#endif
#if IMU_CALIBRATION_ENABLE
    assert(ins_request_calibration());bmi088_info.data_valid=true;bmi088_info.temperature=40;
    bmi088_info.accel[0]=bmi088_info.accel[1]=0;bmi088_info.accel[2]=GRAVITY_ACCEL;
    memset(bmi088_info.gyro,0,sizeof(bmi088_info.gyro));
    ins_calibration_state_update(0);
    assert(ins_calibration_info.saved && ins_calibration_info.state==INS_CALIBRATION_WARMING);
    mock_write_bytes=64;mock_before_write=busy_write_request;
    for(unsigned i=0;i<IMU_CALIBRATION_SAMPLES*IMU_CALIBRATION_WINDOWS;i++)
        ins_calibration_state_update(IMU_CALIBRATION_TEMP_STABLE_MS+i);
    assert(ins_calibration_info.state==INS_CALIBRATION_SAVE_FAILED);
    assert(!ins_calibration_info.request && ins_calibration_info.saved && !ins_info.valid);
    assert(bmi088_info.offsets_gyro_x==saved[0] && heater==0 && ins_calibration_flash_pause);
    float restored[3];assert(imu_calibration_store_load(restored));assert(restored[0]==saved[0]);
#else
    unsigned writes=mock_writes;
    for(unsigned i=0;i<200;i++){ins_calibration_info.request=true;ins_calibration_state_update(i);}
    assert(mock_writes==writes && ins_calibration_info.state==INS_CALIBRATION_DISABLED);
#endif
    puts("Explicit warm calibration, fixed-mode refusal, bounded failures and IMU heater faults passed");
    ready_sensor();steps=0;solver_fail=false;spi_fail=false;
    scheduling_now=101;thermal_test=true;thermal_calls=0;
    if(setjmp(finished)==0)ins_task(NULL);
    assert(thermal_calls==2);thermal_test=false;scheduling_now=0;
#if INS_ALGORITHM == INS_ALGORITHM_VQF
    ready_sensor();steps=0;freefall_test=true;
    accel_regs[BMI088_ACCEL_XOUT_L+4]=accel_regs[BMI088_ACCEL_XOUT_L+5]=0;
    gyro_regs[BMI088_GYRO_CHIP_ID+6]=0x10;gyro_regs[BMI088_GYRO_CHIP_ID+7]=0x27;
    if(setjmp(finished)==0)ins_task(NULL);
    assert(steps==400 && ins_info.valid);freefall_test=false;
#endif
    return 0;
}
