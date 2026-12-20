#include <assert.h>
#include <setjmp.h>
#include <stdio.h>
#include "test_hal.h"
#include "app.h"
#include "control_task.h"
#include "chassis.h"
ChassisInfo chassis;
uint32_t test_primask;
static uint16_t heater=500;
static jmp_buf reset_jump;
void heat_power_control(uint16_t compare) {heater=compare;}
_Noreturn void NVIC_SystemReset(void) {longjmp(reset_jump,1);}
void mcu_init(void) {}
void ins_task(void *p) {UNUSED(p);}
void control_task(void *p) {UNUSED(p);}
void can_task(void *p) {UNUSED(p);}
void detect_task(void *p) {UNUSED(p);}
int xTaskCreate(TaskFunction_t entry,const char *name,uint16_t depth,void *arg,UBaseType_t priority,void *handle)
 {UNUSED(entry);UNUSED(name);UNUSED(depth);UNUSED(arg);UNUSED(priority);UNUSED(handle);return pdPASS;}
void Error_Handler(void) {assert(!"unexpected error");}
int main(void)
{
 for(unsigned i=0;i<4;i++)chassis.output.wheel_current_raw[i]=1000;
 if(setjmp(reset_jump)==0)app_fault_stop();
 assert(test_primask==1 && heater==0);
 for(unsigned i=0;i<4;i++)assert(chassis.output.wheel_current_raw[i]==0);
 puts("fatal fault clears heater and software outputs before reset");return 0;
}
