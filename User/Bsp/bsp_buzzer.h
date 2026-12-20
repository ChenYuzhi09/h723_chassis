#ifndef BSP_BUZZER_H
#define BSP_BUZZER_H

#include <stdint.h>

#ifdef __cplusplus
extern "C"
{
#endif

void bsp_buzzer_init(void);
void bsp_buzzer_set_frequency(uint16_t frequency_hz);

#ifdef __cplusplus
}
#endif

#endif
