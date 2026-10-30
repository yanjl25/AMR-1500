#ifndef AMR_ROTATE_RUNTIME_H
#define AMR_ROTATE_RUNTIME_H
#include "rotate_action.h"
#include "lift_powered_hold.h"
#include "state_snapshot.h"
typedef struct {
    rotate_action_config_t action;
    bool motion_enabled, auto_home;
    int32_t counts_per_turn;
    mechanism_action_scale_t scale;
    lift_powered_hold_config_t powered_hold;
    bool recover_output_on_local_reset;
    bool local_home_without_agent;
} rotate_runtime_config_t;
typedef struct {
    mechanism_action_status_t action;
    mechanism_action_feedback_t feedback;
    lift_powered_hold_status_t powered_hold;
    uint32_t submission_id, session_generation;
    amr_rc_t submission_rc, last_output_rc;
    bool motion_configured, motion_permitted, online, begin_stop_check;
    bool output_fault, output_attempted, auto_home_started;
    int32_t drive_target, last_submitted_target;
    int64_t remaining_udeg, entry_encoder, exit_encoder, center_encoder;
    uint32_t recovery_epoch;
} rotate_runtime_status_t;
amr_rc_t amr_rotate_runtime_init(const rotate_runtime_config_t *config,
    uint32_t boot,amr_time_us_t now);
void amr_rotate_runtime_set_online(bool online);
/** MechanismTask-only, before step; false retains local HOME ownership. */
void amr_rotate_runtime_velocity(bool enabled,int64_t udeg_s);
amr_rc_t amr_rotate_runtime_enqueue(const mechanism_action_request_t *request);
void amr_rotate_runtime_step(const amr_motor_status_t *motor,
    const state_safety_t *safety,const state_bms_t *bms,
    bool motion_allowed,bool ccw_allowed,bool cw_allowed,
    amr_time_us_t now,rotate_runtime_status_t *out);
void amr_rotate_runtime_read(rotate_runtime_status_t *out);
void amr_rotate_runtime_report_output(int32_t target,amr_rc_t rc);
void amr_rotate_runtime_merge_state(const rotate_runtime_status_t *runtime,state_mechanism_t *state);
#endif
