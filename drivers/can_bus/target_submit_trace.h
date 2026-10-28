#ifndef AMR_TARGET_SUBMIT_TRACE_H
#define AMR_TARGET_SUBMIT_TRACE_H
#include "can_bus.h"
/* Called only after HAL_OK, while the existing CAN gate critical section is held.
 * Repeated parking zeros must not overwrite the transition timestamp. */
static inline void amr_target_submit_record(amr_can_target_submit_t *trace,
                                           unsigned index, int32_t value,
                                           amr_time_us_t now)
{
    if ((trace->valid_mask & (1u << index)) != 0u &&
        trace->value[index] != 0 && value == 0) {
        trace->zero_at[index] = now;
        trace->zero_count[index]++;
    }
    trace->value[index] = value;
    trace->at[index] = now;
    trace->count[index]++;
    trace->valid_mask |= 1u << index;
}
#endif
