#include "test_hal.h"

/* H723 调度节拍为 1 kHz。 */
#define pdMS_TO_TICKS(ms) ((TickType_t) (ms))
