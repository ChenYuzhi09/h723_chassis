/**
  ******************************************************************************
  * @file           : app.c
  * @brief          : 应用入口：初始化板级外设，创建全部任务
  ******************************************************************************
  * @attention      : 由 startup_task（最高优先级）调用。它删除自己之前，这里创建的任务都不会运行，
  *                   所以初始化一定在任务开始前完成。
  *                   加任务只在 tasks[] 里加一行。栈以字（4 字节）为单位，从 FreeRTOS 堆
  *                   （configTOTAL_HEAP_SIZE）分配，创建失败说明堆不够。
  ******************************************************************************
  */
#include "app.h"

#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "bsp_mcu.h"
#include "bsp_pwm.h"
#include "control_task.h"
#include "chassis.h"
#include "ins_task.h"
#include "detect_task.h"

typedef struct
{
    TaskFunction_t entry;
    const char    *name;
    uint16_t       stack_words;
    UBaseType_t    priority; /*!< 数字越大越优先；startup_task 是 55，这里都要比它低 */
} TaskConfig;

static const TaskConfig tasks[] = {
    { ins_task, "ins", 1024, 5 }, /* 姿态解算，1 kHz */
    { control_task, "control", 1024, 4 },
    { detect_task, "detect", 1024, 2 },
};

const char *volatile app_fault_task_name;

void app_start(void)
{
    mcu_init();

    for (uint32_t i = 0; i < sizeof(tasks) / sizeof(tasks[0]); i++)
    {
        if (xTaskCreate(tasks[i].entry, tasks[i].name, tasks[i].stack_words, NULL, tasks[i].priority, NULL) != pdPASS)
        {
            Error_Handler();
        }
    }
}

_Noreturn void app_fault_stop(void)
{
    __disable_irq();
    heat_power_control(0);
    for (uint32_t i = 0; i < 4U; i++)
    {
        chassis.output.wheel_current_raw[i] = 0;
    }
    NVIC_SystemReset();
    for (;;)
    {
    }
}
