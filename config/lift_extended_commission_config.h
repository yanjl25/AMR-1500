#ifndef AMR_LIFT_EXTENDED_COMMISSION_CONFIG_H
#define AMR_LIFT_EXTENDED_COMMISSION_CONFIG_H
#include "lift_runtime.h"
/* EMPTY LOAD ONLY. Keep 7mm below the measured 72mm upper limit.
 * Host selects separately gated 2/5/10mm/s groups; no automatic speed increase.
 * Production defaults and the original 5mm commissioning profile stay separate. */
static const lift_runtime_config_t amr_lift_config = {
    .action={.calibrated=true,.home_active_edge=true,
        .minimum=0,.maximum=65000,.zero_offset=0,.max_speed=10000,
        .acceleration=2000,.deceleration=5000,
        .home_fast_speed=2000,.home_fine_speed=500,.home_exit_speed=500,
        .home_max_travel=72000,.home_exit_max_travel=3000,.home_fine_max_travel=3000,
        .home_exit_clearance=500,.position_tolerance=10000,.position_stop_window=200,
        .home_tolerance=500,.standstill_speed=10,
        .feedback_ttl_us=100000,.home_stage_timeout_us=60000000,
        .home_exit_timeout_us=8000000,.home_fine_timeout_us=8000000,
        .stop_timeout_us=3000000,.debounce_us=20000,.settle_us=200000,
        .motion_guard_enabled=true,.motion_min_speed=500,.minimum_progress=50,
        .reverse_tolerance=100,.max_feedback_speed=15000,
        .startup_grace_us=750000,.progress_window_us=1000000},
    .scale={.measured=true,.physical_units_per_rev=5288,.counts_per_rev=65536,
        .velocity_units_per_rpm=17942,.positive_drive_sign=-1},
    .holding_contract_validated=true,.required_holding_kind=LIFT_HOLD_POWERED_POSITION,
    .powered_hold={.feedback_ttl_us=100000,.status_ttl_us=1500000,
        .settle_us=500000,.max_position_span_counts=1223}
};
#endif
