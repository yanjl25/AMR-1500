#ifndef AMR_TEST_POWER_FREERTOS_H
#define AMR_TEST_POWER_FREERTOS_H
#include <stdint.h>
typedef uint32_t TickType_t;
#define pdMS_TO_TICKS(ms) ((TickType_t)(ms))
#endif
