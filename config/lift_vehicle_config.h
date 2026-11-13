#ifndef AMR_LIFT_VEHICLE_CONFIG_H
#define AMR_LIFT_VEHICLE_CONFIG_H
#include "lift_runtime.h"
#include "mechanism_speed_limits.h"
/* RK integration profile, derived from the verified 0/72 mm, 10 mm/s
 * empty-load endpoint-reference configuration. No ground-distance constants.
 * Loaded acceptance and floor odometry calibration are separate stages. */
static const lift_height_map_t amr_lift_measured_height = {
    .count=6,.negative_encoder_margin=500,
    .points={{0,0},{INT64_C(245772)*5288/65536,24000},
        {INT64_C(436205)*5288/65536,45000},
        {INT64_C(617588)*5288/65536,61000},
        {INT64_C(803560)*5288/65536,69000},
        {INT64_C(892364)*5288/65536,72000}}
};
static const lift_runtime_config_t amr_lift_config = {
    .action={.calibrated=true,.home_active_edge=true,
        .minimum=0,.maximum=72000,.zero_offset=0,.max_speed=AMR_LIFT_MAX_SPEED_UM_S,
        .limit_reference_enabled=true,.overtravel_margin=10000,
        .acceleration=2000,.deceleration=5000,
        .home_fast_speed=5000,.home_fine_speed=500,.home_exit_speed=500,
        .home_max_travel=82000,.home_exit_max_travel=3000,.home_fine_max_travel=3000,
        .home_exit_clearance=500,.position_tolerance=10000,.position_stop_window=200,
        .home_tolerance=500,.standstill_speed=10,
        .feedback_ttl_us=100000,.home_stage_timeout_us=110000000,
        .home_exit_timeout_us=15000000,.home_fine_timeout_us=15000000,
        .stop_timeout_us=3000000,.debounce_us=20000,.settle_us=200000,
        .motion_guard_enabled=true,.motion_min_speed=500,.minimum_progress=50,
        .reverse_tolerance=100,.max_feedback_speed=AMR_LIFT_MAX_SPEED_UM_S*3/2,
        .startup_grace_us=750000,.progress_window_us=1000000,
        .height_map=&amr_lift_measured_height},
    .scale={.measured=true,.physical_units_per_rev=5288,.counts_per_rev=65536,
        .velocity_units_per_rpm=17942,.positive_drive_sign=-1},
    .holding_contract_validated=true,.required_holding_kind=LIFT_HOLD_POWERED_POSITION,
#if AMR_ENABLE_VELOCITY_TOPICS
    .recover_output_on_local_reset=true,
    .local_home_without_agent=true,
#endif
    .powered_hold={.feedback_ttl_us=100000,.status_ttl_us=1500000,
        .settle_us=500000,.max_position_span_counts=1223}
};
#endif
