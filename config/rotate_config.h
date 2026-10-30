#ifndef AMR_ROTATE_CONFIG_H
#define AMR_ROTATE_CONFIG_H
#include "rotate_runtime.h"
#include "mechanism_speed_limits.h"
#ifndef AMR_ROTATE_MOTION_ENABLED
#define AMR_ROTATE_MOTION_ENABLED 0
#endif
#ifndef AMR_STARTUP_READONLY
#define AMR_STARTUP_READONLY 0
#endif
#ifndef AMR_ROTATE_AUTO_HOME
#define AMR_ROTATE_AUTO_HOME 1
#endif
/* Speed ceiling is shared with Topic admission and set by the RK profile.
 * Commissioning dynamics/window bounds are initial values, not qualified data. */
static const rotate_runtime_config_t amr_rotate_config={
    .action={.calibrated=true,.max_speed=AMR_ROTATE_MAX_SPEED_UDEG_S,
        .acceleration=100000000,.deceleration=100000000,
        .scan_speed=5000000,.exit_speed=5000000,.exit_clearance=500000,
        .window_min=200000,.window_max=180000000,.search_max=450000000,.exit_max=180000000,
        .position_tolerance=3000000,.stop_window=300000,
        .minimum_progress=200000,.reverse_tolerance=2000000,.max_feedback_speed=AMR_ROTATE_MAX_SPEED_UDEG_S/5*6,
        .feedback_ttl_us=100000,.settle_us=300000,.stop_timeout_us=5000000,
        .progress_window_us=1000000,.startup_grace_us=750000},
    .motion_enabled=AMR_ROTATE_MOTION_ENABLED!=0,
    .auto_home=AMR_STARTUP_READONLY==0 && AMR_ROTATE_AUTO_HOME!=0,
    .counts_per_turn=2312536,
#if AMR_ENABLE_VELOCITY_TOPICS
    .recover_output_on_local_reset=true,
    .local_home_without_agent=true,
#endif
    /* Shared motor conversion uses millidegrees (kernel uses microdegrees).
     * Position uses the exact measured tray count ratio in rotate_runtime. */
    .scale={.measured=true,.physical_units_per_rev=10202,.counts_per_rev=65536,
        .velocity_units_per_rpm=17942,.positive_drive_sign=-1},
    .powered_hold={.feedback_ttl_us=100000,.status_ttl_us=1500000,
        .settle_us=500000,.max_position_span_counts=321}
};
#endif
