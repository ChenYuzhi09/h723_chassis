/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : detect_task.c
  * @brief          : Detect task
  * @author         : GrassFan Wang
  * @date           : 2025/01/22
  * @version        : v1.0
  ******************************************************************************
  * @attention      : None
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "FreeRTOS.h"
#include "task.h"
#include "detect_task.h"
#include "battery_alarm_melody.h"
#include "bsp_adc.h"
#include "bsp_buzzer.h"
#include "can_task.h"
#include "remote_control.h"
#include "motor.h"
#include "ins_task.h"
#include <stdint.h>

volatile DetectInfo detect_info;

#define BATTERY_CHECK_INTERVAL_MS  100U
#define BATTERY_LOW_VOLTAGE_V      20.2f
#define BATTERY_RECOVERY_VOLTAGE_V 20.8f
#define BATTERY_LOW_CONFIRM_MS     1000U

/* 2026-12-13 监测 6S 总电压，确认持续低压并按恢复阈值解除报警。 */
static void detect_battery_state_update(TickType_t now)
{
    static TickType_t low_since;
    static bool       low_pending;
    const float       voltage_v = user_adc_voltage_update();

    detect_info.battery.voltage_v = voltage_v;
    if (detect_info.battery.low)
    {
        detect_info.battery.low = voltage_v < BATTERY_RECOVERY_VOLTAGE_V;
    }
    else if (voltage_v >= BATTERY_LOW_VOLTAGE_V)
    {
        low_pending = false;
    }
    else if (!low_pending)
    {
        low_since   = now;
        low_pending = true;
    }
    else if ((TickType_t) (now - low_since) >= pdMS_TO_TICKS(BATTERY_LOW_CONFIRM_MS))
    {
        low_pending             = false;
        detect_info.battery.low = true;
    }
}

/* 2026-12-13 按音符时长推进低压旋律，电压恢复时静音，下次报警从副歌开头重播。 */
static void detect_battery_melody_update(TickType_t now)
{
    static TickType_t note_started;
    static uint16_t   note_index;
    static bool       playing;
    const uint16_t    note_count = sizeof(battery_alarm_melody) / sizeof(battery_alarm_melody[0]);

    if (!detect_info.battery.low)
    {
        if (playing)
        {
            bsp_buzzer_set_frequency(0U);
            playing = false;
        }
        return;
    }

    if (!playing)
    {
        note_started = now;
        note_index   = 0U;
        playing      = true;
        bsp_buzzer_set_frequency(battery_alarm_melody[note_index].frequency_hz);
        return;
    }

    TickType_t duration = pdMS_TO_TICKS(battery_alarm_melody[note_index].duration_ms);
    if ((TickType_t) (now - note_started) < duration)
    {
        return;
    }

    do
    {
        note_started += duration;
        note_index = (note_index + 1U) % note_count;
        duration   = pdMS_TO_TICKS(battery_alarm_melody[note_index].duration_ms);
    } while ((TickType_t) (now - note_started) >= duration);
    bsp_buzzer_set_frequency(battery_alarm_melody[note_index].frequency_hz);
}

void detect_update(void)
{
    RemoteInfo snapshot;
    remote_chassis_snapshot(&snapshot);
    detect_info.status.remote_online = remote_is_online(&snapshot);
    detect_info.status.imu_valid     = ins_info.valid;
    for (uint8_t i = 0; i < 4U; i++)
    {
        detect_info.status.chassis_motor_online[i] = dji_motor_is_online(&chassis_motor[i]);
    }
    detect_info.status.yaw_motor_online = dm_motor_is_online(&dm_yaw_motor);
}

/**
  * @note turn on:  800
	*       turn off: 4150
	*/

/* USER CODE BEGIN Header_Detect_Task */
/**
* @brief Function implementing the StartDetectTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_Detect_Task */
void detect_task(void *argument)
{
    TickType_t last_wake          = xTaskGetTickCount();
    TickType_t last_battery_check = last_wake;

    for (;;)
    {
        detect_update();
        const TickType_t now = xTaskGetTickCount();
        if ((TickType_t) (now - last_battery_check) >= pdMS_TO_TICKS(BATTERY_CHECK_INTERVAL_MS))
        {
            last_battery_check = now;
            detect_battery_state_update(now);
        }
        detect_battery_melody_update(now);
        vTaskDelayUntil(&last_wake, 1);
    }
}
