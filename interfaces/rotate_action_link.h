#ifndef AMR_ROTATE_ACTION_LINK_H
#define AMR_ROTATE_ACTION_LINK_H
#include "rotate_runtime.h"
#define AMR_ROTATE_GOAL_CAPACITY 8u
#define AMR_ROTATE_RESULT_RETENTION_US 60000000u
/* ROS-independent v1 admission/cache. One ROS task owner, no allocation or IO. */
enum {ROTATE_LINK_PROTOCOL=100,ROTATE_LINK_BUSY,ROTATE_LINK_OLD_SESSION,
    ROTATE_LINK_STALE,ROTATE_LINK_NOT_READY,ROTATE_LINK_SUBMISSION,ROTATE_LINK_DISCONNECTED,ROTATE_LINK_UNKNOWN};
/* Detailed readiness evidence. No relaxed admission or automatic retry. */
enum {ROTATE_READY_OFFLINE=1u,ROTATE_READY_CONFIG=2u,ROTATE_READY_POSITION=4u,
    ROTATE_READY_STOP=8u,ROTATE_READY_HOLD=16u,ROTATE_READY_FB_FUTURE=32u,
    ROTATE_READY_FB_STALE=64u,ROTATE_READY_PHASE=128u,ROTATE_READY_OUTPUT=256u,
    ROTATE_READY_SAFETY_SAMPLE=512u,ROTATE_READY_SAFETY_FUTURE=1024u,
    ROTATE_READY_SAFETY_STALE=2048u,ROTATE_READY_SAFETY_BLOCK=4096u,ROTATE_READY_HOME=8192u};
typedef struct {
    uint8_t operation,uuid[16];
    uint32_t action_id,valid_for_ms,max_speed_mdeg_s,execution_timeout_ms;
    int32_t stamp_sec,target_angle_mdeg;
    uint32_t stamp_nanosec;
} rotate_link_goal_t;
typedef struct {
    bool used,terminal;
    rotate_link_goal_t goal;
    uint32_t internal_id,cancel_id;
    uint8_t ros_status; /* standard GoalStatus: 1/2/3/4/5/6 */
    int64_t accepted_epoch_ns;
    amr_time_us_t terminal_at;
    mechanism_result_t outcome;
    uint16_t reason;
    bool homed,position_valid,stopped_confirmed,holding_verified;
    int32_t angle_mdeg;
} rotate_link_slot_t;
typedef struct {
    rotate_link_slot_t slots[AMR_ROTATE_GOAL_CAPACITY];
    int active;
    int64_t session_start_ns;
    uint32_t last_business_id,next_internal_id,accepted,rejected;
    uint16_t last_reject_reason;
    uint32_t last_not_ready_bits;
    amr_time_us_t last_admission_now,last_feedback_stamp,last_safety_stamp;
} rotate_action_link_t;
void amr_rotate_action_link_start(rotate_action_link_t *link,int64_t session_start_ns,uint32_t internal_seed);
int amr_rotate_action_link_find(const rotate_action_link_t *link,const uint8_t uuid[16]);
amr_rc_t amr_rotate_action_link_prepare(rotate_action_link_t *link,
    const rotate_link_goal_t *goal,const rotate_runtime_status_t *runtime,
    const state_safety_t *safety,amr_time_us_t now,int64_t epoch_now_ns,
    int *slot,bool *duplicate,mechanism_action_request_t *request);
/* Call only after runtime enqueue. A failed enqueue rolls back the reservation. */
void amr_rotate_action_link_commit(rotate_action_link_t *link,int slot,amr_rc_t rc);
amr_rc_t amr_rotate_action_link_cancel(rotate_action_link_t *link,int slot,
    uint32_t boot_generation,amr_time_us_t now,mechanism_action_request_t *request);
void amr_rotate_action_link_cancel_commit(rotate_action_link_t *link,int slot,amr_rc_t rc);
void amr_rotate_action_link_update(rotate_action_link_t *link,
    const rotate_runtime_status_t *runtime,amr_time_us_t now);
#endif
