#ifndef AMR_LIFT_HEIGHT_COMMISSION_CONFIG_H
#define AMR_LIFT_HEIGHT_COMMISSION_CONFIG_H
#include "lift_runtime.h"
/* 2026-10-15 empty-load measurements, relative to the current HOME edge.
 * Raw upward count spans: 0,245772,436205,617588,803560.
 * Heights above HOME: 0,24,45,61,69mm. Ground/chassis heights are NOT constants.
 * Scalar 5288/65536 is an encoder coordinate, followed by this physical map. */
static const lift_height_map_t amr_lift_measured_height = {
#if defined(AMR_LIFT_LIMIT_REFERENCE_BENCH) && AMR_LIFT_LIMIT_REFERENCE_BENCH
    .count=6,.negative_encoder_margin=500,
#else
    .count=5,.negative_encoder_margin=500,
#endif
    .points={{0,0},{INT64_C(245772)*5288/65536,24000},
        {INT64_C(436205)*5288/65536,45000},
        {INT64_C(617588)*5288/65536,61000},
        {INT64_C(803560)*5288/65536,69000}
#if defined(AMR_LIFT_LIMIT_REFERENCE_BENCH) && AMR_LIFT_LIMIT_REFERENCE_BENCH
        /* Initial span from the recorded 72mm full-travel encoder delta.
         * Not a new measured intermediate point. First upper switch corrects
         * the span; the preceding five nonlinear points remain unchanged. */
        ,{INT64_C(892364)*5288/65536,72000}
#endif
    }
};
/* EMPTY LOAD, first corrected-height verification only. Command rates are
 * physical upper bounds. A fixed worst-case gain avoids motor speed steps at
 * calibration knots; actual vertical speed may be below the requested bound.
 * HOME travel guards remain in nominal encoder um before origin is known. */
static const lift_runtime_config_t amr_lift_config = {
    .action={.calibrated=true,.home_active_edge=true,
        .minimum=0,.zero_offset=0,
#if defined(AMR_LIFT_LIMIT_REFERENCE_BENCH) && AMR_LIFT_LIMIT_REFERENCE_BENCH
        .maximum=72000,.limit_reference_enabled=true,.overtravel_margin=10000,
#else
        .maximum=65000,
#endif
#if defined(AMR_LIFT_HEIGHT_SPEED10_BENCH) && AMR_LIFT_HEIGHT_SPEED10_BENCH
        /* Explicit operator-authorized empty-load maximum-speed experiment.
         * Keep low-speed HOME and all existing safety/holding requirements. */
        .max_speed=10000,.acceleration=2000,.deceleration=5000,
#else
        .max_speed=1000,
        .acceleration=500,.deceleration=1000,
#endif
        .home_fast_speed=1000,.home_fine_speed=500,.home_exit_speed=500,
#if defined(AMR_LIFT_LIMIT_REFERENCE_BENCH) && AMR_LIFT_LIMIT_REFERENCE_BENCH
        /* Before HOME there is no physical-height reference: this guard is
         * normalized encoder um. The independent search deadline still wins. */
        .home_max_travel=82000,
#else
        .home_max_travel=72000,
#endif
        .home_exit_max_travel=3000,.home_fine_max_travel=3000,
        .home_exit_clearance=500,.position_tolerance=10000,.position_stop_window=200,
        .home_tolerance=500,.standstill_speed=10,
        .feedback_ttl_us=100000,.home_stage_timeout_us=110000000,
        .home_exit_timeout_us=15000000,.home_fine_timeout_us=15000000,
        .stop_timeout_us=3000000,.debounce_us=20000,.settle_us=200000,
        .motion_guard_enabled=true,.motion_min_speed=500,.minimum_progress=50,
        .reverse_tolerance=100,
#if defined(AMR_LIFT_HEIGHT_SPEED10_BENCH) && AMR_LIFT_HEIGHT_SPEED10_BENCH
        .max_feedback_speed=15000,
#else
        .max_feedback_speed=3000,
#endif
        .startup_grace_us=750000,.progress_window_us=1000000,
        .height_map=&amr_lift_measured_height},
    .scale={.measured=true,.physical_units_per_rev=5288,.counts_per_rev=65536,
        .velocity_units_per_rpm=17942,.positive_drive_sign=-1},
    .holding_contract_validated=true,.required_holding_kind=LIFT_HOLD_POWERED_POSITION,
    .powered_hold={.feedback_ttl_us=100000,.status_ttl_us=1500000,
        .settle_us=500000,.max_position_span_counts=1223}
};
#endif
