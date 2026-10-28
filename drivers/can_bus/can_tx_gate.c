#include "can_tx_gate.h"
#include "critical.h"

static bool rpdo(const amr_can_frame_t *f)
{ return f->id >= 0x401u && f->id <= 0x404u && f->dlc == 4u; }
static bool urgent(const amr_can_frame_t *f)
{
    if (rpdo(f)) {
        return (f->data[0] | f->data[1] | f->data[2] | f->data[3]) == 0u;
    }
    /* SDO expedited write 6040:0 = 0006: stop-verification shutdown. */
    return f->id >= 0x601u && f->id <= 0x604u && f->dlc == 8u &&
        (f->data[0] == 0x2bu || f->data[0] == 0x23u) &&
        f->data[1] == 0x40u && f->data[2] == 0x60u && f->data[3] == 0u &&
        f->data[4] == 6u && f->data[5] == 0u &&
        (f->data[0] == 0x2bu || (f->data[6] == 0u && f->data[7] == 0u));
}

amr_can_tx_result_t amr_can_tx_submit(const amr_can_frame_t *frames, unsigned count,
                                    const amr_can_tx_ops_t *ops, amr_can_tx_gate_t *gate)
{
    amr_can_tx_result_t result = {AMR_ERR_PARAM, 0u, false};
    if (frames == NULL || ops == NULL || gate == NULL || ops->ready == NULL ||
        ops->free_slots == NULL || ops->submit == NULL || count == 0u || count > 2u) {
        return result;
    }
    for (unsigned i = 0u; i < count; ++i) {
        if (frames[i].id > AMR_CAN_STD_ID_MAX || frames[i].dlc > AMR_CAN_DLC_MAX) {
            return result;
        }
    }
    if (count == 2u && (!rpdo(&frames[0]) || !rpdo(&frames[1]) ||
                       frames[0].id == frames[1].id)) { return result; }
    unsigned required;
    if (count == 2u) {
        required = urgent(&frames[0]) && urgent(&frames[1]) ? 2u : 3u;
    } else {
        /* A mechanism target can share the third mailbox with a chassis pair.
         * Pending pair reservation still holds ordinary/nonzero singles. */
        required = rpdo(&frames[0]) || urgent(&frames[0]) ? 1u : 3u;
    }
    amr_critical_enter();
    const amr_time_us_t now = ops->clock_us != NULL ? ops->clock_us() : 0u;
    if (gate->pair_pending && (ops->clock_us == NULL ||
        amr_time_diff(now, gate->pair_at) >= 10000u)) { gate->pair_pending = false; }
    if (!ops->ready()) {
        result.rc = AMR_ERR_NOT_READY;
    } else if (count == 1u && !urgent(&frames[0]) && gate->pair_pending) {
        result.rc = AMR_ERR_BUSY;
        result.deferred = true;
    } else if (ops->free_slots() < required) {
        result.rc = AMR_ERR_BUSY;
        result.deferred = true;
        if (count == 2u && ops->clock_us != NULL) {
            gate->pair_pending = true;
            gate->pair_at = now;
        }
    } else {
        if (count == 2u) { gate->pair_pending = false; }
        result.rc = AMR_OK;
        for (unsigned i = 0u; i < count; ++i) {
            result.rc = ops->submit(&frames[i]);
            if (result.rc != AMR_OK) { break; }
            result.submitted |= (uint8_t)(1u << i);
        }
    }
    amr_critical_exit();
    return result;
}
