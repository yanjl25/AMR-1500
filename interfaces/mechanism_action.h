#ifndef AMR_MECHANISM_ACTION_H
#define AMR_MECHANISM_ACTION_H
#include "amr_types.h"
#include "lift_height_map.h"
#include "lift_endpoint_reference.h"
/* WP-06A private action kernel. Lift: um/um_s, rotary: cumulative microdeg.
 * Input is normalized encoder position, increasing up; height_map is optional.
 * No CAN, GPIO, ROS, allocation or brake release. One owner per context. */
typedef enum {MECHANISM_LIFT,MECHANISM_ROTATE} mechanism_axis_t;
typedef enum {MECHANISM_HOME,MECHANISM_POSITION,MECHANISM_STOP,MECHANISM_CANCEL} mechanism_op_t;
typedef enum {MECHANISM_UNHOMED,MECHANISM_IDLE,MECHANISM_HOME_CLEAR,
    MECHANISM_HOME_SEEK,MECHANISM_HOME_BACKOFF,MECHANISM_HOME_FINE,
    MECHANISM_MOVING,MECHANISM_STOPPING,MECHANISM_FAULT} mechanism_phase_t;
typedef enum {MECHANISM_NONE,MECHANISM_ACCEPTED,MECHANISM_SUCCEEDED,
    MECHANISM_CANCELED,MECHANISM_FAILED,MECHANISM_REJECTED} mechanism_result_t;
typedef enum {MECHANISM_REASON_NONE,MECHANISM_REASON_CONFIG,MECHANISM_REASON_FEEDBACK,
    MECHANISM_REASON_SAFETY,MECHANISM_REASON_LIMIT,MECHANISM_REASON_TRAVEL,
    MECHANISM_REASON_TIMEOUT,MECHANISM_REASON_STOP_TIMEOUT,
    MECHANISM_REASON_HOME_REPEATABILITY,MECHANISM_REASON_RANGE,
    MECHANISM_REASON_DEVICE,MECHANISM_REASON_TIME,MECHANISM_REASON_NO_PROGRESS,
    MECHANISM_REASON_REVERSE,MECHANISM_REASON_OVERSPEED} mechanism_reason_t;
typedef struct {
    bool calibrated;
    /* Feedback zero_active is already normalized/debounced; only its active
     * edge is supported here. Lower limit and home may be the same switch. */
    bool home_active_edge;
    int64_t minimum,maximum,zero_offset;
    int64_t max_speed,acceleration,deceleration;
    int64_t home_fast_speed,home_fine_speed,home_exit_speed,home_max_travel;
    int64_t home_exit_max_travel,home_fine_max_travel;
    int64_t position_tolerance,position_stop_window,home_tolerance,standstill_speed;
    uint32_t feedback_ttl_us,home_stage_timeout_us,stop_timeout_us;
    uint32_t home_exit_timeout_us,home_fine_timeout_us;
    uint32_t debounce_us,settle_us;
    int64_t home_exit_clearance;
    bool motion_guard_enabled;
    int64_t motion_min_speed,minimum_progress,reverse_tolerance,max_feedback_speed;
    uint32_t startup_grace_us,progress_window_us;
    /* NULL preserves the original linear coordinate. Otherwise this immutable
     * map must outlive the context; HOME-relative encoder maps to true height. */
    const lift_height_map_t *height_map;
    bool limit_reference_enabled;
    int64_t overtravel_margin;
} mechanism_action_config_t;
typedef struct {
    mechanism_op_t op;
    uint32_t action_id,boot_generation,cancel_action_id;
    int64_t target,speed_limit;
    amr_time_us_t accepted_at;
    uint32_t timeout_us;
} mechanism_action_request_t;
typedef struct {
    uint32_t boot_generation;
    amr_time_us_t sampled_at;
    int64_t position,velocity;
    bool position_valid,zero_sensor_valid,zero_active;
    bool lower_valid,upper_valid,lower_active,upper_active;
    bool stopped_confirmed,holding_verified;
    uint32_t faults;
} mechanism_action_feedback_t;
typedef struct {
    mechanism_phase_t phase;
    mechanism_result_t result;
    mechanism_reason_t reason;
    uint32_t action_id,boot_generation;
    uint32_t interrupted_action_id;
    mechanism_result_t interrupted_result;
    bool homed,position_valid,stop_requested;
    int64_t target,position,velocity_intent;
} mechanism_action_status_t;
typedef struct {
    mechanism_axis_t axis;
    mechanism_action_config_t config;
    mechanism_action_status_t status;
    mechanism_action_request_t request;
    bool config_valid,have_request,have_step,stable,sensor_clear_stable;
    amr_time_us_t last_step,phase_at,stable_at,clear_at;
    int64_t origin,phase_position,home_edge_position,ramp_remainder;
    mechanism_phase_t after_stop;
    mechanism_result_t after_result;
    bool establish_origin;
    bool progress_started;
    int32_t progress_direction;
    amr_time_us_t progress_at;
    int64_t progress_peak,progress_anchor,clear_position;
    lift_endpoint_reference_t reference;
    bool calibrate_limit,calibration_upper;
    int64_t limit_edge_encoder;
    /* Internal velocity mode; no external action or position goal. */
    bool velocity_mode;
    int32_t velocity_blocked_direction;
    uint32_t velocity_command_generation;
    int64_t velocity_encoder_position;
} mechanism_action_t;
typedef struct {
    bool measured;
    int32_t physical_units_per_rev,counts_per_rev,velocity_units_per_rpm;
    int32_t positive_drive_sign; /* lift up: -1 in the historical bench */
} mechanism_action_scale_t;
amr_rc_t amr_mechanism_action_feedback_units(const mechanism_action_scale_t *scale,
    int32_t raw_position,int32_t raw_velocity,int64_t *position,int64_t *velocity);
amr_rc_t amr_mechanism_action_drive_units(const mechanism_action_scale_t *scale,
    int64_t physical_velocity,int32_t *drive_velocity);
amr_rc_t amr_mechanism_action_init(mechanism_action_t *ctx,mechanism_axis_t axis,
    const mechanism_action_config_t *cfg,uint32_t boot_generation,amr_time_us_t now);
amr_rc_t amr_mechanism_action_submit(mechanism_action_t *ctx,
    const mechanism_action_request_t *request,const mechanism_action_feedback_t *feedback,
    bool motion_allowed,amr_time_us_t now);
amr_rc_t amr_mechanism_action_step(mechanism_action_t *ctx,
    const mechanism_action_feedback_t *feedback,bool motion_allowed,amr_time_us_t now);
void amr_mechanism_action_read(const mechanism_action_t *ctx,mechanism_action_status_t *out);
/** Zero-only link interruption, preserving an established reference. Feedback,
 * limit and stopping guards remain active. Unfinished HOME still aborts. */
void amr_mechanism_action_link_stop(mechanism_action_t *ctx,
    const mechanism_action_feedback_t *feedback,amr_time_us_t now);
amr_rc_t amr_mechanism_action_physical_feedback(const mechanism_action_t *ctx,
    const mechanism_action_feedback_t *encoder,mechanism_action_feedback_t *physical);
amr_rc_t amr_mechanism_action_encoder_velocity(const mechanism_action_t *ctx,int64_t *velocity);
/** One-owner velocity path. HOME/STOPPING continue through their normal kernel;
 * velocity is ignored until referenced IDLE. Zero/reversal requests verified
 * stop/hold; ordinary limits block that direction until a new command generation.
 * Guards remain active; malformed desired speed fails closed. */
amr_rc_t amr_mechanism_velocity_step(mechanism_action_t *ctx,
    const mechanism_action_feedback_t *feedback,bool allowed,int64_t velocity,
    uint32_t command_generation,amr_time_us_t now);
#endif
