#include "supercap.h"

/* 2026-12-07 编码超电 0x210 命令，DCDC 表示直流变换器。 */
void can_supercap_command_encode(uint8_t data[SUPERCAP_FRAME_SIZE], uint16_t power_limit_w,
                                 uint16_t buffer_energy_j, bool dcdc_enable, SupercapBufferSource source)
{
    data[0] = (uint8_t)(power_limit_w >> 8);
    data[1] = (uint8_t)power_limit_w;
    data[2] = (uint8_t)(buffer_energy_j > UINT8_MAX ? UINT8_MAX : buffer_energy_j);
    data[3] = dcdc_enable ? 1U : 0U;
    data[4] = (uint8_t)source;
    data[5] = 0U;
    data[6] = 0U;
    data[7] = 0U;
}

/* 2026-12-07 解码超电 0x211 反馈，功率高字节在前，单位转换为 W。 */
bool can_supercap_feedback_decode(const uint8_t data[SUPERCAP_FRAME_SIZE], SupercapFeedback *feedback)
{
    if (data[0] > 1U || data[1] > SUPERCAP_BUFFER_LOCAL || data[4] > 100U)
    {
        return false;
    }

    const uint16_t power_centi_w = ((uint16_t)data[2] << 8) | data[3];
    *feedback = (SupercapFeedback) {
        .chassis_power_w = power_centi_w / 100.0f,
        .cap_energy_percent = data[4],
        .buffer_energy_j = data[5],
        .buffer_source = (SupercapBufferSource)data[1],
        .dcdc_enabled = data[0] != 0U,
    };
    return true;
}
