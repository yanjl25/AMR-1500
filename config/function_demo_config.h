#ifndef AMR_FUNCTION_DEMO_CONFIG_H
#define AMR_FUNCTION_DEMO_CONFIG_H
#include <stdbool.h>
#include <stdint.h>
/* Explicit EMPTY-LOAD demo only. The normal host-link safety, time/sequence,
 * TTL and local supervisor remain mandatory after this additional envelope. */
static inline bool amr_demo_velocity_permitted(int32_t linear, int32_t angular)
{
    return linear >= -100 && linear <= 100 && angular >= -200 && angular <= 200 &&
           (linear == 0 || angular == 0);
}
#endif
