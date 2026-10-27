#include "rotate_ros_action.h"
#include "rotate_action_link.h"
#include "FreeRTOS.h"
#include "task.h"
#include <rmw_microros/rmw_microros.h>
#include <rcl/error_handling.h>
#include <amr_msgs/action/rotate.h>
#include <action_msgs/msg/goal_status_array.h>
#include <action_msgs/srv/cancel_goal.h>
#include <rosidl_runtime_c/message_type_support_struct.h>
#include <rosidl_runtime_c/service_type_support_struct.h>
#include <limits.h>
#include <string.h>
#if defined(AMR_ENABLE_MICROROS) && AMR_ENABLE_MICROROS
#include <rmw_microxrcedds_c/config.h>
/* rq/rotate/_action/cancel_goalRequest plus NUL requires 37 bytes. */
_Static_assert(RMW_UXRCE_TOPIC_NAME_MAX_LENGTH >= 37,
    "Rotate Action standard DDS service topic names exceed this micro-ROS library capacity");
_Static_assert(RMW_UXRCE_MAX_PUBLISHERS >= 9 && RMW_UXRCE_MAX_SUBSCRIPTIONS >= 2 &&
    RMW_UXRCE_MAX_SERVICES >= 6 && RMW_UXRCE_MAX_WAIT_SETS >= 3,
    "Lift/Rotate static entity pools require colcon-mechanisms.meta");
#endif

#define RESULT_WAITERS 8u
typedef struct {bool used;int slot;rmw_request_id_t header;} result_waiter_t;
static rcl_service_t s_goal_service,s_result_service,s_cancel_service;
static rcl_publisher_t s_feedback_pub,s_status_pub;
static rcl_wait_set_t s_wait;
static bool s_wait_ready;
static bool s_goal_ready,s_result_ready,s_cancel_ready,s_feedback_ready,s_status_ready;
/* Static bounded storage, including variable-length standard ROS sequences. */
static rotate_action_link_t s_link;
static result_waiter_t s_waiters[RESULT_WAITERS];
static rotate_runtime_status_t s_runtime;
static state_snapshot_t s_state;
static amr_msgs__action__Rotate_SendGoal_Request s_goal_request;
static amr_msgs__action__Rotate_SendGoal_Response s_goal_response;
static amr_msgs__action__Rotate_GetResult_Request s_result_request;
static amr_msgs__action__Rotate_GetResult_Response s_result_response;
static action_msgs__srv__CancelGoal_Request s_cancel_request;
static action_msgs__srv__CancelGoal_Response s_cancel_response;
static action_msgs__msg__GoalInfo s_cancel_info;
static amr_msgs__action__Rotate_FeedbackMessage s_feedback;
static action_msgs__msg__GoalStatusArray s_status;
static action_msgs__msg__GoalStatus s_status_storage[AMR_ROTATE_GOAL_CAPACITY];
static amr_time_us_t s_last_status,s_last_feedback;
void amr_rotate_ros_action_diagnostics(uint32_t *accepted,uint32_t *rejected,uint16_t *reason)
{
    if(accepted!=NULL){*accepted=s_link.accepted;}
    if(rejected!=NULL){*rejected=s_link.rejected;}
    if(reason!=NULL){*reason=s_link.last_reject_reason;}
}

static builtin_interfaces__msg__Time epoch_time(int64_t ns)
{
    return (builtin_interfaces__msg__Time){(int32_t)(ns/1000000000LL),(uint32_t)(ns%1000000000LL)};
}
void amr_rotate_ros_action_start(int64_t epoch)
{
    const uint32_t seed=s_link.next_internal_id;
    amr_rotate_action_link_start(&s_link,epoch,seed);
    memset(s_waiters,0,sizeof(s_waiters));s_last_status=s_last_feedback=0;
}
static void fill_result(int slot,uint16_t unknown_reason)
{
    memset(&s_result_response,0,sizeof(s_result_response));
    if(slot<0){s_result_response.result.reason=unknown_reason;return;}
    const rotate_link_slot_t *record=&s_link.slots[slot];
    s_result_response.status=(int8_t)record->ros_status;
    s_result_response.result.action_id=record->goal.action_id;
    s_result_response.result.outcome=(uint8_t)record->outcome;
    s_result_response.result.reason=record->reason;
    s_result_response.result.homed=record->homed;
    s_result_response.result.position_valid=record->position_valid;
    s_result_response.result.final_angle_mdeg=record->angle_mdeg;
    s_result_response.result.stopped_confirmed=record->stopped_confirmed;
    s_result_response.result.holding_verified=record->holding_verified;
}
static bool take_goal(amr_time_us_t now,int64_t epoch)
{
    rmw_request_id_t header={0};
    const rcl_ret_t take=rcl_take_request(&s_goal_service,&header,&s_goal_request);
    if(take==RCL_RET_SERVICE_TAKE_FAILED){return true;}
    if(take!=RCL_RET_OK){return false;}
    rotate_link_goal_t goal={.operation=s_goal_request.goal.operation,
        .action_id=s_goal_request.goal.action_id,.stamp_sec=s_goal_request.goal.stamp.sec,
        .stamp_nanosec=s_goal_request.goal.stamp.nanosec,
        .valid_for_ms=s_goal_request.goal.valid_for_ms,
        .target_angle_mdeg=s_goal_request.goal.target_angle_mdeg,
        .max_speed_mdeg_s=s_goal_request.goal.max_speed_mdeg_s,
        .execution_timeout_ms=s_goal_request.goal.execution_timeout_ms};
    memcpy(goal.uuid,s_goal_request.goal_id.uuid,16);
    mechanism_action_request_t request;int slot=-1;bool duplicate=false;
    state_snapshot_read(&s_state);amr_rotate_runtime_read(&s_runtime);
    /* MechanismTask can preempt this low-priority ROS task and refresh the
     * snapshots after tick() captured its time. Sample clocks AFTER copying
     * inputs, otherwise genuinely fresh samples can appear to be in future. */
    now=(amr_time_us_t)((uint32_t)xTaskGetTickCount()*1000u);
    epoch=rmw_uros_epoch_nanos();
    amr_rc_t rc=amr_rotate_action_link_prepare(&s_link,&goal,&s_runtime,&s_state.safety,
        now,epoch,&slot,&duplicate,&request);
    if(rc==AMR_OK && !duplicate){
        rc=amr_rotate_runtime_enqueue(&request);amr_rotate_action_link_commit(&s_link,slot,rc);
    }
    memset(&s_goal_response,0,sizeof(s_goal_response));s_goal_response.accepted=rc==AMR_OK;
    if(s_goal_response.accepted){s_goal_response.stamp=epoch_time(s_link.slots[slot].accepted_epoch_ns);}
    return rcl_send_response(&s_goal_service,&header,&s_goal_response)==RCL_RET_OK;
}
static bool take_result(void)
{
    rmw_request_id_t header={0};
    const rcl_ret_t take=rcl_take_request(&s_result_service,&header,&s_result_request);
    if(take==RCL_RET_SERVICE_TAKE_FAILED){return true;}
    if(take!=RCL_RET_OK){return false;}
    const int slot=amr_rotate_action_link_find(&s_link,s_result_request.goal_id.uuid);
    if(slot<0 || s_link.slots[slot].terminal){
        fill_result(slot,ROTATE_LINK_UNKNOWN);
        return rcl_send_response(&s_result_service,&header,&s_result_response)==RCL_RET_OK;
    }
    for(unsigned i=0;i<RESULT_WAITERS;i++){
        if(s_waiters[i].used && s_waiters[i].header.sequence_number==header.sequence_number &&
            memcmp(s_waiters[i].header.writer_guid,header.writer_guid,sizeof(header.writer_guid))==0){return true;}
    }
    for(unsigned i=0;i<RESULT_WAITERS;i++){
        if(!s_waiters[i].used){s_waiters[i]=(result_waiter_t){true,slot,header};return true;}
    }
    /* Bounded query capacity. This reply conveys no terminal movement result. */
    fill_result(-1,ROTATE_LINK_BUSY);
    return rcl_send_response(&s_result_service,&header,&s_result_response)==RCL_RET_OK;
}
static bool uuid_zero(const uint8_t uuid[16])
{
    for(unsigned i=0;i<16;i++){if(uuid[i]!=0){return false;}}return true;
}
static bool take_cancel(amr_time_us_t now)
{
    rmw_request_id_t header={0};
    const rcl_ret_t take=rcl_take_request(&s_cancel_service,&header,&s_cancel_request);
    if(take==RCL_RET_SERVICE_TAKE_FAILED){return true;}
    if(take!=RCL_RET_OK){return false;}
    memset(&s_cancel_response,0,sizeof(s_cancel_response));
    s_cancel_response.goals_canceling.data=&s_cancel_info;
    s_cancel_response.goals_canceling.capacity=1;
    const uint8_t *uuid=s_cancel_request.goal_info.goal_id.uuid;
    const bool all_uuid=uuid_zero(uuid);
    const int specified=amr_rotate_action_link_find(&s_link,uuid);
    const int64_t cutoff=(int64_t)s_cancel_request.goal_info.stamp.sec*1000000000LL+
        s_cancel_request.goal_info.stamp.nanosec;
    const int active=s_link.active;
    bool selected=false;
    if(active>=0){
        const rotate_link_slot_t *record=&s_link.slots[active];
        selected=specified==active || (all_uuid && cutoff==0) ||
            (cutoff>0 && record->accepted_epoch_ns<=cutoff);
    }
    if(s_cancel_request.goal_info.stamp.sec<0 ||
        s_cancel_request.goal_info.stamp.nanosec>=1000000000u){
        s_cancel_response.return_code=1; /* REJECTED */
    }else if(selected){
        amr_rc_t rc=AMR_OK;
        if(s_link.slots[active].ros_status!=3){
            mechanism_action_request_t request;
            amr_rotate_runtime_read(&s_runtime);
            rc=amr_rotate_action_link_cancel(&s_link,active,s_runtime.action.boot_generation,now,&request);
            if(rc==AMR_OK){rc=amr_rotate_runtime_enqueue(&request);}
            amr_rotate_action_link_cancel_commit(&s_link,active,rc);
        }
        if(rc==AMR_OK){
            s_cancel_info.goal_id=s_cancel_request.goal_info.goal_id;
            memcpy(s_cancel_info.goal_id.uuid,s_link.slots[active].goal.uuid,16);
            s_cancel_info.stamp=epoch_time(s_link.slots[active].accepted_epoch_ns);
            s_cancel_response.goals_canceling.size=1;
        }else{s_cancel_response.return_code=1;}
    }else if(!all_uuid){s_cancel_response.return_code=specified<0?2:3;}
    return rcl_send_response(&s_cancel_service,&header,&s_cancel_response)==RCL_RET_OK;
}
bool amr_rotate_ros_action_tick(amr_time_us_t now,int64_t epoch,uint32_t uptime)
{
    if(rcl_wait_set_clear(&s_wait)!=RCL_RET_OK ||
       rcl_wait_set_add_service(&s_wait,&s_goal_service,NULL)!=RCL_RET_OK ||
       rcl_wait_set_add_service(&s_wait,&s_result_service,NULL)!=RCL_RET_OK ||
       rcl_wait_set_add_service(&s_wait,&s_cancel_service,NULL)!=RCL_RET_OK){return false;}
    const rcl_ret_t waited=rcl_wait(&s_wait,0);
    if(waited!=RCL_RET_OK && waited!=RCL_RET_TIMEOUT){return false;}
    amr_rotate_runtime_read(&s_runtime);
    now=(amr_time_us_t)((uint32_t)xTaskGetTickCount()*1000u);
    amr_rotate_action_link_update(&s_link,&s_runtime,now);
    /* Micro XRCE-DDS reports ERROR, rather than a benign empty take, when
     * a service has no buffered request. Consume only wait-set ready entries;
     * native desktop RMWs can hide an unconditional empty-take bug. */
    if((s_wait.services[0]!=NULL && !take_goal(now,epoch)) ||
       (s_wait.services[2]!=NULL && !take_cancel(now)) ||
       (s_wait.services[1]!=NULL && !take_result())){return false;}
    /* Service handlers can refresh s_runtime or enqueue a new request. Keep
     * cached record fields, phase and remaining distance on one snapshot. */
    amr_rotate_runtime_read(&s_runtime);
    now=(amr_time_us_t)((uint32_t)xTaskGetTickCount()*1000u);
    amr_rotate_action_link_update(&s_link,&s_runtime,now);
    for(unsigned i=0;i<RESULT_WAITERS;i++){
        if(s_waiters[i].used && s_link.slots[s_waiters[i].slot].terminal){
            fill_result(s_waiters[i].slot,0);
            if(rcl_send_response(&s_result_service,&s_waiters[i].header,&s_result_response)!=RCL_RET_OK){return false;}
            s_waiters[i].used=false;
        }
    }
    /* take_goal() can reserve a slot after link_update() in this same tick.
     * The mechanism queue has not necessarily consumed that request yet.
     * Do not label the previous runtime / zero-initialized slot as feedback
     * for the new UUID. Wait for its internal ID (or its cancel interruption).
     * The next tick updates both record and runtime from the same snapshot. */
    const bool feedback_matches_runtime=s_link.active>=0 &&
        (s_runtime.action.action_id==s_link.slots[s_link.active].internal_id ||
         s_runtime.action.interrupted_action_id==s_link.slots[s_link.active].internal_id);
    if(feedback_matches_runtime && amr_time_diff(now,s_last_feedback)>=100000u){
        const rotate_link_slot_t *record=&s_link.slots[s_link.active];
        memset(&s_feedback,0,sizeof(s_feedback));memcpy(s_feedback.goal_id.uuid,record->goal.uuid,16);
        s_feedback.feedback.uptime_ms=uptime;s_feedback.feedback.action_id=record->goal.action_id;
        s_feedback.feedback.phase=(uint8_t)s_runtime.action.phase;
        s_feedback.feedback.homed=record->homed;s_feedback.feedback.position_valid=record->position_valid;
        s_feedback.feedback.angle_mdeg=record->angle_mdeg;
        s_feedback.feedback.target_angle_mdeg=record->goal.target_angle_mdeg;
        const int64_t error=s_runtime.remaining_udeg/1000;
        s_feedback.feedback.error_mdeg=error<INT32_MIN?INT32_MIN:error>INT32_MAX?INT32_MAX:(int32_t)error;
        s_feedback.feedback.faults=s_runtime.feedback.faults;
        s_feedback.feedback.stopped_confirmed=record->stopped_confirmed;
        s_feedback.feedback.holding_verified=record->holding_verified;
        if(rcl_publish(&s_feedback_pub,&s_feedback,NULL)!=RCL_RET_OK){return false;}
        s_last_feedback=now;
    }
    if(amr_time_diff(now,s_last_status)>=200000u){
        s_status.status_list.data=s_status_storage;s_status.status_list.capacity=AMR_ROTATE_GOAL_CAPACITY;
        s_status.status_list.size=0;
        for(unsigned i=0;i<AMR_ROTATE_GOAL_CAPACITY;i++){
            if(s_link.slots[i].used){
                action_msgs__msg__GoalStatus *entry=&s_status_storage[s_status.status_list.size++];
                memcpy(entry->goal_info.goal_id.uuid,s_link.slots[i].goal.uuid,16);
                entry->goal_info.stamp=epoch_time(s_link.slots[i].accepted_epoch_ns);
                entry->status=(int8_t)s_link.slots[i].ros_status;
            }
        }
        if(rcl_publish(&s_status_pub,&s_status,NULL)!=RCL_RET_OK){return false;}s_last_status=now;
    }
    return true;
}
bool amr_rotate_ros_action_init(rcl_node_t *node)
{
    s_goal_service=rcl_get_zero_initialized_service();s_result_service=rcl_get_zero_initialized_service();
    s_cancel_service=rcl_get_zero_initialized_service();s_feedback_pub=rcl_get_zero_initialized_publisher();
    s_status_pub=rcl_get_zero_initialized_publisher();
    s_wait=rcl_get_zero_initialized_wait_set();s_wait_ready=false;
    s_goal_ready=s_result_ready=s_cancel_ready=s_feedback_ready=s_status_ready=false;
    rcl_service_options_t service=rcl_service_get_default_options();
    service.qos=rmw_qos_profile_services_default;
    service.qos.depth=4;
    s_goal_ready=rcl_service_init(&s_goal_service,node,
        ROSIDL_GET_SRV_TYPE_SUPPORT(amr_msgs,action,Rotate_SendGoal),"rotate/_action/send_goal",&service)==RCL_RET_OK;
    if(!s_goal_ready){return false;}
    s_result_ready=rcl_service_init(&s_result_service,node,
        ROSIDL_GET_SRV_TYPE_SUPPORT(amr_msgs,action,Rotate_GetResult),"rotate/_action/get_result",&service)==RCL_RET_OK;
    if(!s_result_ready){return false;}
    s_cancel_ready=rcl_service_init(&s_cancel_service,node,
        ROSIDL_GET_SRV_TYPE_SUPPORT(action_msgs,srv,CancelGoal),"rotate/_action/cancel_goal",&service)==RCL_RET_OK;
    if(!s_cancel_ready){return false;}
    rcl_publisher_options_t pub=rcl_publisher_get_default_options();pub.qos.depth=1;
    s_feedback_ready=rcl_publisher_init(&s_feedback_pub,node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(amr_msgs,action,Rotate_FeedbackMessage),"rotate/_action/feedback",&pub)==RCL_RET_OK;
    if(!s_feedback_ready){return false;}
    pub.qos.durability=RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL;
    s_status_ready=rcl_publisher_init(&s_status_pub,node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(action_msgs,msg,GoalStatusArray),"rotate/_action/status",&pub)==RCL_RET_OK;
    if(!s_status_ready){return false;}
    s_wait_ready=rcl_wait_set_init(&s_wait,0,0,0,0,3,0,node->context,
        rcl_get_default_allocator())==RCL_RET_OK;
    return s_wait_ready;
}
void amr_rotate_ros_action_fini(rcl_node_t *node)
{
    if(s_wait_ready && rcl_wait_set_fini(&s_wait)!=RCL_RET_OK){rcl_reset_error();}
    s_wait_ready=false;
    if(s_status_ready && rcl_publisher_fini(&s_status_pub,node)!=RCL_RET_OK){rcl_reset_error();}
    if(s_feedback_ready && rcl_publisher_fini(&s_feedback_pub,node)!=RCL_RET_OK){rcl_reset_error();}
    if(s_cancel_ready && rcl_service_fini(&s_cancel_service,node)!=RCL_RET_OK){rcl_reset_error();}
    if(s_result_ready && rcl_service_fini(&s_result_service,node)!=RCL_RET_OK){rcl_reset_error();}
    if(s_goal_ready && rcl_service_fini(&s_goal_service,node)!=RCL_RET_OK){rcl_reset_error();}
    s_goal_ready=s_result_ready=s_cancel_ready=s_feedback_ready=s_status_ready=false;
}
