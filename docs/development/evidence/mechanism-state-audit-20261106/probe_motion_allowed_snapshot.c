#include "startup_gate_private.h"
#include <stdio.h>
#include <stdint.h>
int main(void) {
    const uint32_t mask=SS_P_CHASSIS|SS_P_LIFT_POSITION|SS_P_ROTATE_POSITION;
    amr_startup_status_t original={0},captured;
    original.enabled=true;original.have_sample=true;
    original.stamp=1000000u;original.decision.permits=mask;
    amr_startup_gate_publish(&original,original.stamp,true);
    amr_startup_read(&captured);
    const uint32_t caller_now=1000000u;
    const int before=amr_startup_permitted(mask,caller_now);
    /* Same permissions; only a newer Supervisor publication after caller time. */
    original.stamp=1001000u;
    amr_startup_gate_publish(&original,original.stamp,true);
    const int stale=amr_startup_permitted(mask,caller_now);
    const int fresh=amr_startup_permitted(mask,original.stamp);
    const int snapshot=captured.have_sample &&
        (uint32_t)(caller_now-captured.stamp)<AMR_STARTUP_TTL_US &&
        (captured.decision.permits&mask)==mask;
    const int expired=amr_startup_permitted(mask,original.stamp+AMR_STARTUP_TTL_US);
    printf("{\"before\":%d,\"live_after_new_publication_old_now\":%d,\"live_fresh_now\":%d,\"captured_snapshot\":%d,\"expired\":%d}\n",
           before,stale,fresh,snapshot,expired);
    return !(before && !stale && fresh && snapshot && !expired);
}
