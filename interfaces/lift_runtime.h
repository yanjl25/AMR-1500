#ifndef AMR_LIFT_RUNTIME_H
#define AMR_LIFT_RUNTIME_H
#include "mechanism_action.h"
#include "motor_device.h"
#include "state_snapshot.h"
#include "lift_powered_hold.h"

/* Internal STM32 handoff. Queue admission is not actuator execution.
 * Init before tasks; step has one MechanismTask owner. Other methods use short
 * critical sections. No ROS dependency, allocation, CAN or fault reset here. */
typedef struct {
    mechanism_action_config_t action;
    mechanism_action_scale_t scale;
    bool holding_contract_validated;
    lift_holding_kind_t required_holding_kind;
    lift_powered_hold_config_t powered_hold;
    bool recover_output_on_local_reset;
    bool local_home_without_agent;
} lift_runtime_config_t;
typedef struct {
    bool observed, verified;
    uint32_t boot_generation;
    amr_time_us_t stamp;
    lift_holding_kind_t kind;
    /* Bind stateful powered-hold evidence to this exact stop interval. */
    amr_time_us_t stop_at;
} lift_holding_evidence_t;
typedef struct {
    mechanism_action_status_t action;
    mechanism_action_feedback_t feedback;
    uint32_t submission_id, session_generation;
    amr_rc_t submission_rc;
    bool motion_configured, online;
    int32_t drive_target;
    bool begin_stop_check;
    int32_t last_submitted_target;
    amr_rc_t last_output_rc;
    bool output_attempted, output_fault;
    lift_powered_hold_status_t powered_hold;
    /* Position feedback is projected from the HOME-relative encoder map
     * only while this is true; unhomed position is not an absolute height. */
    bool height_feedback_mapped;
    bool limit_reference_enabled,limit_stop_pending;
    lift_endpoint_reference_t limit_reference;
    int64_t limit_edge_encoder;
    uint32_t recovery_epoch; /* published only after verified local rearm */
} lift_runtime_status_t;

amr_rc_t amr_lift_runtime_init(const lift_runtime_config_t *config,
    uint32_t boot_generation, amr_time_us_t now);
void amr_lift_runtime_set_online(bool online);
/** MechanismTask-only, before step. enabled selects referenced velocity mode;
 * false leaves the local HOME kernel in control. No queueing or ROS ownership. */
void amr_lift_runtime_velocity(bool enabled,int64_t um_s,uint32_t generation);
amr_rc_t amr_lift_runtime_enqueue(const mechanism_action_request_t *request);
void amr_lift_runtime_step(const amr_motor_status_t *motor,
    const state_safety_t *safety, bool motion_allowed,
    bool up_allowed, bool down_allowed, const lift_holding_evidence_t *holding,
    amr_time_us_t now, lift_runtime_status_t *out);
void amr_lift_runtime_read(lift_runtime_status_t *out);
/* MechanismTask reports local CAN submission; AMR_OK is not drive execution.
 * BUSY is retried next tick; other failures on nonzero latch an output fault. */
void amr_lift_runtime_report_output(int32_t target, amr_rc_t rc);
/* Pure feedback normalization; no default zero or stale target proves stop.
 * stop_at is the beginning of the current zero-output interval. */
void amr_lift_feedback_capture(const amr_motor_status_t *motor,
    const state_safety_t *safety, const mechanism_action_scale_t *scale,
    uint32_t boot_generation, amr_time_us_t stop_at,
    const lift_holding_evidence_t *holding, amr_time_us_t now,
    mechanism_action_feedback_t *out);
void amr_lift_runtime_merge_state(const lift_runtime_status_t *runtime,
    state_mechanism_t *state);
#endif
