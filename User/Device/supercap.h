#ifndef SUPERCAP_H
#define SUPERCAP_H

#include <stdbool.h>
#include <stdint.h>

#define SUPERCAP_COMMAND_CAN_ID  0x210U
#define SUPERCAP_FEEDBACK_CAN_ID 0x211U
#define SUPERCAP_FRAME_SIZE      8U

typedef enum
{
    SUPERCAP_BUFFER_FROM_CAN = 0,
    SUPERCAP_BUFFER_LOCAL = 1,
} SupercapBufferSource;

typedef struct
{
    float chassis_power_w; /* 电容控制器报告的底盘功率，W。 */
    uint8_t cap_energy_percent; /* 超级电容剩余能量，百分比。 */
    uint8_t buffer_energy_j; /* 反馈的缓冲能量，J。 */
    SupercapBufferSource buffer_source; /* 缓冲能量采用 CAN 输入或电容本地计算。 */
    bool dcdc_enabled; /* 反馈中的 DC/DC 实际使能状态。 */
} SupercapFeedback;

void can_supercap_command_encode(uint8_t data[SUPERCAP_FRAME_SIZE], uint16_t power_limit_w,
                                 uint16_t buffer_energy_j, bool dcdc_enable, SupercapBufferSource source);
bool can_supercap_feedback_decode(const uint8_t data[SUPERCAP_FRAME_SIZE], SupercapFeedback *feedback);

#endif
