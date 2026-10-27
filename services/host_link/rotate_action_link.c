#include "rotate_action_link.h"
#include "startup_supervisor.h"
#include <limits.h>
#include <string.h>
static bool uuid_zero(const uint8_t uuid[16])
{
    for(unsigned i=0;i<16;i++){if(uuid[i]!=0){return false;}}return true;
}
static bool equal(const rotate_link_goal_t *a,const rotate_link_goal_t *b)
{
    return a->operation==b->operation && a->action_id==b->action_id &&
        a->stamp_sec==b->stamp_sec && a->stamp_nanosec==b->stamp_nanosec &&
        a->valid_for_ms==b->valid_for_ms && a->target_angle_mdeg==b->target_angle_mdeg &&
        a->max_speed_mdeg_s==b->max_speed_mdeg_s && a->execution_timeout_ms==b->execution_timeout_ms;
}
static uint32_t next_id(rotate_action_link_t *l)
{l->next_internal_id++;if(l->next_internal_id==0){l->next_internal_id++;}return l->next_internal_id;}
void amr_rotate_action_link_start(rotate_action_link_t *l,int64_t epoch,uint32_t seed)
{
    if(l==NULL){return;}memset(l,0,sizeof(*l));l->active=-1;l->session_start_ns=epoch;l->next_internal_id=seed;
}
int amr_rotate_action_link_find(const rotate_action_link_t *l,const uint8_t uuid[16])
{
    if(l==NULL || uuid==NULL){return -1;}
    for(unsigned i=0;i<AMR_ROTATE_GOAL_CAPACITY;i++){
        if(l->slots[i].used && memcmp(l->slots[i].goal.uuid,uuid,16)==0){return (int)i;}
    }return -1;
}
static amr_rc_t reject(rotate_action_link_t *l,uint16_t reason,amr_rc_t rc)
{l->rejected++;l->last_reject_reason=reason;return rc;}
static uint32_t readiness(const rotate_runtime_status_t *r,const state_safety_t *s,
                         uint8_t operation,amr_time_us_t now)
{
    uint32_t bits=0;
    if(!r->online){bits|=ROTATE_READY_OFFLINE;}
    if(!r->motion_configured || !r->motion_permitted){bits|=ROTATE_READY_CONFIG;}
    if(!r->feedback.position_valid){bits|=ROTATE_READY_POSITION;}
    if(!r->feedback.stopped_confirmed){bits|=ROTATE_READY_STOP;}
    if(!r->feedback.holding_verified){bits|=ROTATE_READY_HOLD;}
    if(!amr_time_reached(now,r->feedback.sampled_at)){bits|=ROTATE_READY_FB_FUTURE;}
    else if(amr_time_diff(now,r->feedback.sampled_at)>=100000u){bits|=ROTATE_READY_FB_STALE;}
    if(r->action.phase==MECHANISM_STOPPING || r->action.phase==MECHANISM_FAULT || r->action.result==MECHANISM_ACCEPTED){bits|=ROTATE_READY_PHASE;}
    if(r->output_fault){bits|=ROTATE_READY_OUTPUT;}
    if(s==NULL || !s->sampled || !s->io_valid){bits|=ROTATE_READY_SAFETY_SAMPLE;}
    if(s!=NULL){
        if(!amr_time_reached(now,s->stamp)){bits|=ROTATE_READY_SAFETY_FUTURE;}
        else if(amr_time_diff(now,s->stamp)>=100000u){bits|=ROTATE_READY_SAFETY_STALE;}
        if(s->estop || s->bumper_front || s->bumper_rear || s->low_battery){bits|=ROTATE_READY_SAFETY_BLOCK;}
    }
    if(operation==1 && !r->action.homed){bits|=ROTATE_READY_HOME;}
    return bits;
}
amr_rc_t amr_rotate_action_link_prepare(rotate_action_link_t *l,const rotate_link_goal_t *g,
    const rotate_runtime_status_t *r,const state_safety_t *s,amr_time_us_t now,
    int64_t epoch,int *slot,bool *duplicate,mechanism_action_request_t *request)
{
    if(l==NULL || g==NULL || r==NULL || slot==NULL || duplicate==NULL || request==NULL){return AMR_ERR_PARAM;}
    *slot=-1;*duplicate=false;memset(request,0,sizeof(*request));
    for(unsigned i=0;i<AMR_ROTATE_GOAL_CAPACITY;i++){
        if(l->slots[i].used && l->slots[i].terminal &&
           amr_time_diff(now,l->slots[i].terminal_at)>=AMR_ROTATE_RESULT_RETENTION_US){l->slots[i].used=false;}
    }
    const int existing=amr_rotate_action_link_find(l,g->uuid);
    if(existing>=0){
        if(!equal(&l->slots[existing].goal,g)){return reject(l,ROTATE_LINK_PROTOCOL,AMR_ERR_PARAM);}
        *slot=existing;*duplicate=true;return AMR_OK;
    }
    if(uuid_zero(g->uuid) || g->operation>1 || g->action_id==0 ||
       g->stamp_sec<=0 || g->stamp_nanosec>=1000000000u ||
       g->valid_for_ms==0 || g->valid_for_ms>1000 || g->max_speed_mdeg_s==0 ||
       g->max_speed_mdeg_s>100000 || g->execution_timeout_ms<1000 ||
       g->execution_timeout_ms>120000 || g->target_angle_mdeg< -359000 ||
       g->target_angle_mdeg>359000 || (g->operation==0 && g->target_angle_mdeg!=0)){
        return reject(l,ROTATE_LINK_PROTOCOL,AMR_ERR_PARAM);
    }
    const int64_t stamp=(int64_t)g->stamp_sec*1000000000LL+g->stamp_nanosec;
    if(l->session_start_ns<=0 || stamp<l->session_start_ns ||
       (l->last_business_id!=0 && (int32_t)(g->action_id-l->last_business_id)<=0)){
        return reject(l,ROTATE_LINK_OLD_SESSION,AMR_ERR_STATE);
    }
    /* v1 requires a common clock: future timestamps are rejected, no margin
     * which could admit a queued request from a previous connection. */
    if(epoch<=0 || stamp>epoch || epoch-stamp>=(int64_t)g->valid_for_ms*1000000LL){
        return reject(l,ROTATE_LINK_STALE,AMR_ERR_TIMEOUT);
    }
    if(l->active>=0){return reject(l,ROTATE_LINK_BUSY,AMR_ERR_BUSY);}
    if(!amr_startup_command_allowed(g->operation==0?SS_P_ROTATE_HOME:SS_P_ROTATE_POSITION,
        now,(uint32_t)((epoch-stamp+999LL)/1000LL))){
        return reject(l,ROTATE_LINK_NOT_READY,AMR_ERR_NOT_READY);
    }
    l->last_admission_now=now;l->last_feedback_stamp=r->feedback.sampled_at;
    l->last_safety_stamp=s==NULL?0:s->stamp;
    l->last_not_ready_bits=readiness(r,s,g->operation,now);
    if(l->last_not_ready_bits!=0){
        return reject(l,ROTATE_LINK_NOT_READY,AMR_ERR_NOT_READY);
    }
    int free_slot=-1;
    for(unsigned i=0;i<AMR_ROTATE_GOAL_CAPACITY;i++){
        if(!l->slots[i].used){free_slot=(int)i;break;}
    }
    if(free_slot<0){return reject(l,ROTATE_LINK_BUSY,AMR_ERR_BUSY);}
    rotate_link_slot_t *record=&l->slots[free_slot];memset(record,0,sizeof(*record));
    record->used=true;record->goal=*g;record->internal_id=next_id(l);
    record->accepted_epoch_ns=epoch;record->ros_status=1;record->outcome=MECHANISM_ACCEPTED;
    *request=(mechanism_action_request_t){.op=g->operation==0?MECHANISM_HOME:MECHANISM_POSITION,
        .action_id=record->internal_id,.boot_generation=r->action.boot_generation,
        .target=(int64_t)g->target_angle_mdeg*1000,.speed_limit=(int64_t)g->max_speed_mdeg_s*1000,
        .accepted_at=now,.timeout_us=g->execution_timeout_ms*1000};
    l->active=free_slot;*slot=free_slot;return AMR_OK;
}
void amr_rotate_action_link_commit(rotate_action_link_t *l,int slot,amr_rc_t rc)
{
    if(l==NULL || slot<0 || (unsigned)slot>=AMR_ROTATE_GOAL_CAPACITY){return;}
    if(rc==AMR_OK){l->last_business_id=l->slots[slot].goal.action_id;l->accepted++;}
    else{l->slots[slot].used=false;l->active=-1;(void)reject(l,ROTATE_LINK_SUBMISSION,rc);}
}
amr_rc_t amr_rotate_action_link_cancel(rotate_action_link_t *l,int slot,uint32_t boot,
    amr_time_us_t now,mechanism_action_request_t *request)
{
    if(l==NULL || request==NULL || slot<0 || slot!=l->active){return AMR_ERR_STATE;}
    rotate_link_slot_t *record=&l->slots[slot];
    if(record->cancel_id!=0){return AMR_ERR_BUSY;}
    record->cancel_id=next_id(l);
    *request=(mechanism_action_request_t){.op=MECHANISM_CANCEL,.action_id=record->cancel_id,
        .boot_generation=boot,.cancel_action_id=record->internal_id,.accepted_at=now,
        .timeout_us=120000000};return AMR_OK;
}
void amr_rotate_action_link_cancel_commit(rotate_action_link_t *l,int slot,amr_rc_t rc)
{
    if(l==NULL || slot<0 || (unsigned)slot>=AMR_ROTATE_GOAL_CAPACITY){return;}
    if(rc==AMR_OK){l->slots[slot].ros_status=3;}
    else{l->slots[slot].cancel_id=0;}
}
void amr_rotate_action_link_update(rotate_action_link_t *l,const rotate_runtime_status_t *r,amr_time_us_t now)
{
    if(l==NULL || r==NULL){return;}
    for(unsigned i=0;i<AMR_ROTATE_GOAL_CAPACITY;i++){
        rotate_link_slot_t *record=&l->slots[i];
        if(record->used && record->terminal &&
           amr_time_diff(now,record->terminal_at)>=AMR_ROTATE_RESULT_RETENTION_US){record->used=false;}
    }
    if(l->active<0){return;}
    rotate_link_slot_t *record=&l->slots[l->active];
    const bool direct=r->action.action_id==record->internal_id;
    const bool interrupted=r->action.interrupted_action_id==record->internal_id;
    if(direct || interrupted){
        record->homed=r->action.homed;record->position_valid=r->action.position_valid;
        
        record->angle_mdeg=(int32_t)(amr_rotate_wrap(r->action.position)/1000);
        record->stopped_confirmed=r->feedback.stopped_confirmed;
        record->holding_verified=r->feedback.holding_verified;record->reason=(uint16_t)r->action.reason;
        if(record->ros_status!=3 && r->action.result==MECHANISM_ACCEPTED){record->ros_status=2;}
        const mechanism_result_t outcome=interrupted?r->action.interrupted_result:r->action.result;
        if(outcome==MECHANISM_SUCCEEDED || outcome==MECHANISM_CANCELED || outcome==MECHANISM_FAILED){
            record->outcome=outcome;record->terminal=true;
            record->ros_status=outcome==MECHANISM_SUCCEEDED?4:outcome==MECHANISM_CANCELED?5:6;
            if(outcome!=MECHANISM_FAILED &&
               (!r->feedback.position_valid || !r->feedback.stopped_confirmed ||
                !r->feedback.holding_verified || !amr_time_reached(now,r->feedback.sampled_at) ||
                amr_time_diff(now,r->feedback.sampled_at)>=100000u)){
                record->outcome=MECHANISM_FAILED;record->ros_status=6;
                record->reason=MECHANISM_REASON_FEEDBACK;
            }
        }else if(r->action.reason==MECHANISM_REASON_STOP_TIMEOUT){
            record->terminal=true;record->outcome=MECHANISM_FAILED;record->ros_status=6;
        }
    }
    if(!record->terminal && r->submission_id==record->internal_id && r->submission_rc!=AMR_OK){
        record->terminal=true;record->outcome=MECHANISM_FAILED;record->ros_status=6;
        record->reason=ROTATE_LINK_SUBMISSION;
    }
    if(record->terminal){record->terminal_at=now;l->active=-1;}
}
