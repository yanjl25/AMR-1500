#ifndef AMR_LIFT_ACTION_LINK_H
#define AMR_LIFT_ACTION_LINK_H
#include "lift_runtime.h"
#define AMR_LIFT_GOAL_CAPACITY 8u
#define AMR_LIFT_RESULT_RETENTION_US 60000000u
/* ROS-independent v1 admission/cache. One ROS task owner, no allocation or IO. */
enum {LIFT_LINK_PROTOCOL=100,LIFT_LINK_BUSY,LIFT_LINK_OLD_SESSION,
    LIFT_LINK_STALE,LIFT_LINK_NOT_READY,LIFT_LINK_SUBMISSION,LIFT_LINK_DISCONNECTED,LIFT_LINK_UNKNOWN};
/* Detailed readiness evidence. No relaxed admission or automatic retry. */
enum {LIFT_READY_OFFLINE=1u,LIFT_READY_CONFIG=2u,LIFT_READY_POSITION=4u,
    LIFT_READY_STOP=8u,LIFT_READY_HOLD=16u,LIFT_READY_FB_FUTURE=32u,
    LIFT_READY_FB_STALE=64u,LIFT_READY_PHASE=128u,LIFT_READY_OUTPUT=256u,
    LIFT_READY_SAFETY_SAMPLE=512u,LIFT_READY_SAFETY_FUTURE=1024u,
    LIFT_READY_SAFETY_STALE=2048u,LIFT_READY_SAFETY_BLOCK=4096u,LIFT_READY_HOME=8192u};
typedef struct {
    uint8_t operation,uuid[16];
    uint32_t action_id,valid_for_ms,max_speed_um_s,execution_timeout_ms;
    int32_t stamp_sec,target_height_mm;
    uint32_t stamp_nanosec;
} lift_link_goal_t;
typedef struct {
    bool used,terminal;
    lift_link_goal_t goal;
    uint32_t internal_id,cancel_id;
    uint8_t ros_status; /* standard GoalStatus: 1/2/3/4/5/6 */
    int64_t accepted_epoch_ns;
    amr_time_us_t terminal_at;
    mechanism_result_t outcome;
    uint16_t reason;
    bool homed,position_valid,stopped_confirmed,holding_verified;
    int32_t height_um;
} lift_link_slot_t;
typedef struct {
    lift_link_slot_t slots[AMR_LIFT_GOAL_CAPACITY];
    int active;
    int64_t session_start_ns;
    uint32_t last_business_id,next_internal_id,accepted,rejected;
    uint16_t last_reject_reason;
    uint32_t last_not_ready_bits;
    amr_time_us_t last_admission_now,last_feedback_stamp,last_safety_stamp;
} lift_action_link_t;
void amr_lift_action_link_start(lift_action_link_t *link,int64_t session_start_ns,uint32_t internal_seed);
int amr_lift_action_link_find(const lift_action_link_t *link,const uint8_t uuid[16]);
amr_rc_t amr_lift_action_link_prepare(lift_action_link_t *link,
    const lift_link_goal_t *goal,const lift_runtime_status_t *runtime,
    const state_safety_t *safety,amr_time_us_t now,int64_t epoch_now_ns,
    int *slot,bool *duplicate,mechanism_action_request_t *request);
/* Call only after runtime enqueue. A failed enqueue rolls back the reservation. */
void amr_lift_action_link_commit(lift_action_link_t *link,int slot,amr_rc_t rc);
amr_rc_t amr_lift_action_link_cancel(lift_action_link_t *link,int slot,
    uint32_t boot_generation,amr_time_us_t now,mechanism_action_request_t *request);
void amr_lift_action_link_cancel_commit(lift_action_link_t *link,int slot,amr_rc_t rc);
void amr_lift_action_link_update(lift_action_link_t *link,
    const lift_runtime_status_t *runtime,amr_time_us_t now);
#endif
