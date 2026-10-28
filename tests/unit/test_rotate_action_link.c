#include "rotate_action_link.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
static rotate_action_link_t link;
static rotate_runtime_status_t runtime;
static state_safety_t safety;
static uint32_t now;
static int64_t epoch;
static void reset(void)
{
    now=1000000;epoch=100000000000LL;
    memset(&runtime,0,sizeof(runtime));memset(&safety,0,sizeof(safety));
    runtime.online=runtime.motion_configured=runtime.motion_permitted=true;runtime.action.boot_generation=7;
    runtime.feedback.position_valid=runtime.feedback.stopped_confirmed=runtime.feedback.holding_verified=true;
    runtime.feedback.sampled_at=safety.stamp=now;safety.sampled=safety.io_valid=true;
    amr_rotate_action_link_start(&link,epoch-1000000000LL,0);
}
static rotate_link_goal_t goal(uint32_t id)
{
    rotate_link_goal_t g={.action_id=id,.operation=0,.valid_for_ms=500,
        .max_speed_mdeg_s=2000,.execution_timeout_ms=60000,
        .stamp_sec=(int32_t)(epoch/1000000000LL),.stamp_nanosec=(uint32_t)(epoch%1000000000LL)};
    memcpy(g.uuid,&id,sizeof(id));return g;
}
static amr_rc_t prepare(rotate_link_goal_t *g,int *slot,bool *dup,mechanism_action_request_t *r)
{return amr_rotate_action_link_prepare(&link,g,&runtime,&safety,now,epoch,slot,dup,r);}
static int accept(rotate_link_goal_t *g,mechanism_action_request_t *r)
{
    int slot;bool dup;
    const amr_rc_t rc=prepare(g,&slot,&dup,r);
    if(rc!=AMR_OK){fprintf(stderr,"accept rc=%d reason=%u ready=%lu result=%d\n",rc,link.last_reject_reason,(unsigned long)link.last_not_ready_bits,runtime.action.result);}
    assert(rc==AMR_OK && !dup);
    amr_rotate_action_link_commit(&link,slot,AMR_OK);return slot;
}
static void finish(mechanism_action_request_t *r,mechanism_result_t result)
{
    runtime.action.action_id=r->action_id;runtime.action.result=result;
    runtime.action.homed=runtime.action.position_valid=true;runtime.action.position=21000000;
    runtime.feedback.sampled_at=now;
    amr_rotate_action_link_update(&link,&runtime,now);
}
static void admission_and_clock(void)
{
    reset();int slot;bool dup;mechanism_action_request_t r;rotate_link_goal_t g=goal(1);
    g.stamp_sec=98;assert(prepare(&g,&slot,&dup,&r)==AMR_ERR_STATE);
    g=goal(1);g.stamp_nanosec=1;assert(prepare(&g,&slot,&dup,&r)==AMR_ERR_TIMEOUT);
    g=goal(1);g.stamp_sec=99;g.stamp_nanosec=500000000;
    assert(prepare(&g,&slot,&dup,&r)==AMR_ERR_TIMEOUT); /* Exact TTL boundary. */
    g=goal(1);g.target_angle_mdeg=1;assert(prepare(&g,&slot,&dup,&r)==AMR_ERR_PARAM);
    g=goal(1);g.operation=1;g.target_angle_mdeg=359001;assert(prepare(&g,&slot,&dup,&r)==AMR_ERR_PARAM);
    g=goal(1);g.max_speed_mdeg_s=100001;assert(prepare(&g,&slot,&dup,&r)==AMR_ERR_PARAM);
    g=goal(1);runtime.motion_configured=false;assert(prepare(&g,&slot,&dup,&r)==AMR_ERR_NOT_READY);
    runtime.motion_configured=true;safety.estop=true;assert(prepare(&g,&slot,&dup,&r)==AMR_ERR_NOT_READY);
    safety.estop=false;runtime.feedback.sampled_at=now-100000;
    assert(prepare(&g,&slot,&dup,&r)==AMR_ERR_NOT_READY);
}
static void snapshot_clock_order(void)
{
    reset();int slot;bool dup;mechanism_action_request_t r;rotate_link_goal_t g=goal(1);
    /* Higher-priority producer refreshed its copy after an old ROS tick. */
    runtime.feedback.sampled_at=now+1000;
    assert(prepare(&g,&slot,&dup,&r)==AMR_ERR_NOT_READY);
    assert(link.last_not_ready_bits==ROTATE_READY_FB_FUTURE);
    now+=1000;epoch+=1000000;
    assert(prepare(&g,&slot,&dup,&r)==AMR_OK);
    assert(link.last_not_ready_bits==0 && link.last_admission_now==now);
    reset();g=goal(1);safety.stamp=now+1000;
    assert(prepare(&g,&slot,&dup,&r)==AMR_ERR_NOT_READY);
    assert(link.last_not_ready_bits==ROTATE_READY_SAFETY_FUTURE);
    now+=1000;epoch+=1000000;
    assert(prepare(&g,&slot,&dup,&r)==AMR_OK);
    reset();g=goal(1);runtime.feedback.holding_verified=false;
    assert(prepare(&g,&slot,&dup,&r)==AMR_ERR_NOT_READY);
    assert(link.last_not_ready_bits==ROTATE_READY_HOLD);
    runtime.feedback.holding_verified=true;runtime.feedback.sampled_at=now-100000;
    assert(prepare(&g,&slot,&dup,&r)==AMR_ERR_NOT_READY);
    assert(link.last_not_ready_bits==ROTATE_READY_FB_STALE);
}
static void duplicate_busy_and_rollback(void)
{
    reset();int slot;bool dup;mechanism_action_request_t r,duplicate;
    rotate_link_goal_t g=goal(1);slot=accept(&g,&r);
    assert(prepare(&g,&slot,&dup,&duplicate)==AMR_OK && dup && duplicate.action_id==0);
    assert(link.accepted==1 && link.active==slot);
    rotate_link_goal_t conflict=g;conflict.max_speed_mdeg_s=1000;
    assert(prepare(&conflict,&slot,&dup,&duplicate)==AMR_ERR_PARAM);
    rotate_link_goal_t second=goal(2);assert(prepare(&second,&slot,&dup,&duplicate)==AMR_ERR_BUSY);
    finish(&r,MECHANISM_SUCCEEDED);assert(link.active==-1);
    now+=1000000;epoch+=1000000000; /* Duplicate no longer fresh: query, not execute. */
    assert(prepare(&g,&slot,&dup,&duplicate)==AMR_OK && dup && link.slots[slot].terminal);
    rotate_link_goal_t same_id=goal(1);same_id.uuid[15]=1;
    assert(prepare(&same_id,&slot,&dup,&duplicate)==AMR_ERR_STATE);
    runtime.feedback.sampled_at=safety.stamp=now;second=goal(2);
    assert(prepare(&second,&slot,&dup,&duplicate)==AMR_OK);
    amr_rotate_action_link_commit(&link,slot,AMR_ERR_BUSY);
    assert(link.active==-1 && !link.slots[slot].used && link.last_business_id==1);
}
static void cache_capacity_retention(void)
{
    reset();mechanism_action_request_t r;
    for(unsigned i=1;i<=AMR_ROTATE_GOAL_CAPACITY;i++){
        rotate_link_goal_t g=goal(i);const int slot=accept(&g,&r);finish(&r,MECHANISM_SUCCEEDED);
        assert(link.slots[slot].terminal && link.slots[slot].angle_mdeg==21000);
    }
    int slot;bool dup;rotate_link_goal_t ninth=goal(9);
    assert(prepare(&ninth,&slot,&dup,&r)==AMR_ERR_BUSY);
    now+=AMR_ROTATE_RESULT_RETENTION_US-1;
    amr_rotate_action_link_update(&link,&runtime,now);
    assert(link.slots[0].used);
    now++;amr_rotate_action_link_update(&link,&runtime,now);
    assert(!link.slots[0].used);
    epoch+=AMR_ROTATE_RESULT_RETENTION_US*1000LL;
    runtime.feedback.sampled_at=safety.stamp=now;ninth=goal(9);(void)accept(&ninth,&r);
}
static void cancellation_and_proof(void)
{
    reset();mechanism_action_request_t r,cancel;rotate_link_goal_t g=goal(9);
    const int slot=accept(&g,&r);
    assert(amr_rotate_action_link_cancel(&link,slot,7,now,&cancel)==AMR_OK);
    assert(cancel.action_id!=r.action_id && cancel.cancel_action_id==r.action_id);
    amr_rotate_action_link_cancel_commit(&link,slot,AMR_OK);
    assert(link.slots[slot].ros_status==3 && !link.slots[slot].terminal);
    runtime.action.action_id=cancel.action_id;runtime.action.interrupted_action_id=r.action_id;
    runtime.action.result=runtime.action.interrupted_result=MECHANISM_ACCEPTED;
    runtime.feedback.holding_verified=false;
    amr_rotate_action_link_update(&link,&runtime,now);assert(!link.slots[slot].terminal);
    runtime.action.result=runtime.action.interrupted_result=MECHANISM_CANCELED;
    runtime.feedback.holding_verified=true;
    amr_rotate_action_link_update(&link,&runtime,now);
    assert(link.slots[slot].terminal && link.slots[slot].ros_status==5);
    reset();g=goal(1);const int other=accept(&g,&r);
    runtime.feedback.holding_verified=false;finish(&r,MECHANISM_SUCCEEDED);
    assert(link.slots[other].ros_status==6 && link.slots[other].reason==MECHANISM_REASON_FEEDBACK);
}
static void timeout_submission_and_reconnect_identity(void)
{
    reset();mechanism_action_request_t r;rotate_link_goal_t g=goal(1);int slot=accept(&g,&r);
    runtime.action.action_id=r.action_id;runtime.action.result=MECHANISM_ACCEPTED;
    runtime.action.reason=MECHANISM_REASON_STOP_TIMEOUT;runtime.feedback.stopped_confirmed=false;
    amr_rotate_action_link_update(&link,&runtime,now);
    assert(link.slots[slot].terminal && link.slots[slot].ros_status==6 && !link.slots[slot].stopped_confirmed);
    const uint32_t seed=link.next_internal_id;
    amr_rotate_action_link_start(&link,epoch,seed);runtime.action.reason=MECHANISM_REASON_NONE;
    runtime.action.action_id=0;runtime.action.result=MECHANISM_NONE;
    runtime.feedback.stopped_confirmed=true;g=goal(1);slot=accept(&g,&r);
    assert(r.action_id>seed);
    runtime.submission_id=r.action_id;runtime.submission_rc=AMR_ERR_NOT_READY;
    amr_rotate_action_link_update(&link,&runtime,now);
    assert(link.slots[slot].terminal && link.slots[slot].reason==ROTATE_LINK_SUBMISSION);
}
int main(void)
{
    admission_and_clock();snapshot_clock_order();duplicate_busy_and_rollback();cache_capacity_retention();
    cancellation_and_proof();timeout_submission_and_reconnect_identity();
    puts("rotate_action_link: 6 admission/clock/cache/cancel/result/session groups passed");return 0;
}
