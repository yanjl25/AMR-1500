#include "safety_status.h"
#include "safety_supervisor.h"
#include <string.h>

void amr_safety_status_capture(uint16_t di_bits, uint16_t do_bits, bool io_valid,
                               amr_time_us_t now, state_safety_t *out)
{
    fault_bitmap_t faults;
    unsigned i;
    if (out == NULL) { return; }
    memset(out, 0, sizeof(*out));
    out->di_bits = di_bits & 0xffu;
    out->do_bits = do_bits & 0xffu;
    faults = amr_safety_faults();
    out->estop = (faults & (FAULT_BIT_ESTOP|FAULT_BIT_SOFT_ESTOP)) != 0u;
    out->bumper_front = (faults & FAULT_BIT_BUMPER_FRONT) != 0u;
    out->bumper_rear = (faults & FAULT_BIT_BUMPER_REAR) != 0u;
    out->bms_offline = !amr_safety_bms_online();
    out->low_battery = false; /* SOC decisions are owned by RK. */
    for (i = 0; i < (unsigned)AMR_MOVE_COUNT; ++i) {
        if (!amr_safety_dir_allowed((amr_move_dir_t)i)) {
            out->blocked_directions |= (uint16_t)(1u << i);
        }
    }
    out->sampled = true;
    out->io_valid = io_valid;
    out->stamp = now;
}

bool amr_safety_status_valid(const state_safety_t *s, amr_time_us_t now)
{
    return s != NULL && s->sampled && s->io_valid &&
           amr_time_reached(now, s->stamp) && amr_time_diff(now, s->stamp) < 100000u;
}
