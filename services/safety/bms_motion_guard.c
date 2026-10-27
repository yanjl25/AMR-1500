#include "bms_motion_guard.h"
#include "bms_status.h"
#include "safety_supervisor.h"
#include "state_snapshot.h"

static bool s_required;

void amr_bms_motion_guard_init(bool required)
{
    s_required = required;
    amr_safety_require_bms(required);
}

void amr_bms_motion_guard_update(amr_time_us_t now)
{
    state_bms_t sample;
    bms_status_view_t view;
    if (!s_required) { return; }
    state_snapshot_read_bms(&sample);
    amr_bms_status_view(&sample, now, &view);
    amr_safety_update_bms_online(view.bms_online);
    /* Telemetry only: neither communication loss nor SOC changes permission. */
}
