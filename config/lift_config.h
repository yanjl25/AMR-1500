#ifndef AMR_LIFT_CONFIG_H
#define AMR_LIFT_CONFIG_H
#include "lift_runtime.h"
#if defined(AMR_RK_INTEGRATION) && AMR_RK_INTEGRATION
#include "lift_vehicle_config.h"
#elif defined(AMR_LIFT_ACTION_COMMISSION_BENCH) && AMR_LIFT_ACTION_COMMISSION_BENCH
#if defined(AMR_LIFT_HEIGHT_MAP_BENCH) && AMR_LIFT_HEIGHT_MAP_BENCH
#include "lift_height_commission_config.h"
#elif defined(AMR_LIFT_EXTENDED_COMMISSION_BENCH) && AMR_LIFT_EXTENDED_COMMISSION_BENCH
#include "lift_extended_commission_config.h"
#else
#include "lift_commission_config.h"
#endif
#else
/* Confirmed: 72 mm, max 10 mm/s, final acceptance +/-10 mm, drive owns brake.
 * Candidate homing rates: 2 / 0.5 / 1 mm/s. Unknown dynamics, repeatability,
 * stop/holding evidence and home edge/offset are deliberately not approved.
 * Historical 5360 um/rev is retained at full precision, pending recheck.
 * Velocity uses the documented/corrected 17942 units/rpm, same as chassis.
 * Even enabling the runtime build does not authorize movement. */
static const lift_runtime_config_t amr_lift_config = {
    .action={.calibrated=false,.home_active_edge=false,
        .minimum=0,.maximum=72000,.max_speed=10000,
        .home_fast_speed=2000,.home_fine_speed=500,.home_exit_speed=1000,
        .position_tolerance=10000,.feedback_ttl_us=100000},
    .scale={.measured=false,.physical_units_per_rev=5360,.counts_per_rev=65536,
        .velocity_units_per_rpm=17942,.positive_drive_sign=-1},
    .holding_contract_validated=false,
    .required_holding_kind=LIFT_HOLD_UNSPECIFIED,
    /* Read-only evidence collection; not approval for production movement. */
    .powered_hold={.feedback_ttl_us=100000,.status_ttl_us=1500000,
        .settle_us=5000000,.max_position_span_counts=1223}
};
#endif
#endif
