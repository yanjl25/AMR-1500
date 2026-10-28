#ifndef AMR_ROTATE_ACTION_H
#define AMR_ROTATE_ACTION_H
#include "mechanism_action.h"

/* All angles/rates here are cumulative microdegrees / microdegrees per second.
 * Pure, allocation-free kernel. The IN02 input is a reference window, not a
 * directional travel limit. POSITION sign selects route; zero selects shortest. */
#define AMR_ROTATE_TURN INT64_C(360000000)
typedef struct {
    bool calibrated;
    int64_t max_speed, acceleration, deceleration;
    int64_t scan_speed, exit_speed, exit_clearance;
    int64_t window_min, window_max, search_max, exit_max;
    int64_t position_tolerance, stop_window;
    int64_t minimum_progress, reverse_tolerance, max_feedback_speed;
    uint32_t feedback_ttl_us, settle_us, stop_timeout_us;
    uint32_t progress_window_us, startup_grace_us;
} rotate_action_config_t;
typedef struct {
    rotate_action_config_t config;
    mechanism_action_status_t status;
    mechanism_action_request_t request;
    bool configured, have_request, have_step, stable, have_entry, have_exit;
    bool clear_seen, homing, progress_started;
    amr_time_us_t last_step, phase_at, stable_at, progress_at;
    int64_t origin, entry_encoder, exit_encoder, center_encoder;
    int64_t phase_position, clear_position, absolute_target;
    int64_t progress_anchor, progress_peak;
    int32_t progress_direction;
    mechanism_phase_t after_stop;
    mechanism_result_t after_result;
    bool velocity_mode;
} rotate_action_t;
int64_t amr_rotate_wrap(int64_t angle);
amr_rc_t amr_rotate_route(int64_t current, int64_t command,
    int64_t tolerance, int64_t *delta);
amr_rc_t amr_rotate_action_init(rotate_action_t *ctx,
    const rotate_action_config_t *config, uint32_t boot, amr_time_us_t now);
amr_rc_t amr_rotate_action_submit(rotate_action_t *ctx,
    const mechanism_action_request_t *request,
    const mechanism_action_feedback_t *feedback, bool allowed, amr_time_us_t now);
void amr_rotate_action_step(rotate_action_t *ctx,
    const mechanism_action_feedback_t *feedback, bool allowed, amr_time_us_t now);
void amr_rotate_action_link_stop(rotate_action_t *ctx,
    const mechanism_action_feedback_t *feedback,amr_time_us_t now);
void amr_rotate_velocity_step(rotate_action_t *ctx,
    const mechanism_action_feedback_t *feedback,bool allowed,int64_t velocity,amr_time_us_t now);
#endif
