#define _POSIX_C_SOURCE 200809L
#include "rotate_ros_action.h"
#include "rotate_runtime.h"
#include <time.h>
#include <string.h>
/* Host-only simulated mechanism. No CAN, UDP Agent, GPIO or STM32 access. */
static bool ready,active;
static rotate_runtime_status_t runtime;
static mechanism_action_request_t request;
static uint64_t began_ns;
static uint32_t sample_stamp;
/* Deliberately leave accepted requests queued across a feedback period. This
 * models the ROS task running before the independent mechanism task. */
static struct {mechanism_action_request_t request;uint64_t due;} queue[8];
static unsigned queue_head,queue_count;
static uint64_t monotonic_ns(void)
{struct timespec t;clock_gettime(CLOCK_MONOTONIC,&t);return (uint64_t)t.tv_sec*1000000000ULL+(uint64_t)t.tv_nsec;}
static int64_t epoch_ns(void)
{struct timespec t;clock_gettime(CLOCK_REALTIME,&t);return (int64_t)t.tv_sec*1000000000LL+t.tv_nsec;}
void amr_rotate_runtime_read(rotate_runtime_status_t *out)
{
    const uint64_t now=monotonic_ns();
    while(queue_count!=0 && now>=queue[queue_head].due){
        const mechanism_action_request_t *r=&queue[queue_head].request;
        if(r->op==MECHANISM_CANCEL){
            runtime.action.interrupted_action_id=runtime.action.action_id;
            runtime.action.interrupted_result=MECHANISM_ACCEPTED;
        }else{runtime.action.interrupted_action_id=0;runtime.action.interrupted_result=MECHANISM_NONE;}
        request=*r;runtime.action.action_id=r->action_id;runtime.action.result=MECHANISM_ACCEPTED;
        runtime.action.phase=r->op==MECHANISM_CANCEL?MECHANISM_STOPPING:
            r->op==MECHANISM_HOME?MECHANISM_HOME_FINE:MECHANISM_MOVING;
        runtime.remaining_udeg=r->target-runtime.action.position;
        runtime.feedback.stopped_confirmed=runtime.feedback.holding_verified=false;
        runtime.submission_id=r->action_id;runtime.submission_rc=AMR_OK;
        active=true;began_ns=now;queue_head=(queue_head+1)%8;queue_count--;
    }
    if(active && monotonic_ns()-began_ns>=350000000ULL){
        runtime.action.result=request.op==MECHANISM_CANCEL?MECHANISM_CANCELED:MECHANISM_SUCCEEDED;
        runtime.action.phase=MECHANISM_IDLE;
        runtime.action.homed=runtime.action.position_valid=true;
        if(request.op!=MECHANISM_CANCEL){runtime.action.position=request.target;}
        else{runtime.action.interrupted_result=MECHANISM_CANCELED;}
        runtime.feedback.stopped_confirmed=runtime.feedback.holding_verified=true;active=false;
    }
    runtime.online=true;runtime.motion_configured=runtime.motion_permitted=ready;
    runtime.feedback.position_valid=true;runtime.feedback.sampled_at=sample_stamp;
    *out=runtime;
}
amr_rc_t amr_rotate_runtime_enqueue(const mechanism_action_request_t *r)
{
    if(!ready){return AMR_ERR_NOT_READY;}
    if(queue_count==8){return AMR_ERR_BUSY;}
    const unsigned tail=(queue_head+queue_count)%8;
    queue[tail].request=*r;queue[tail].due=monotonic_ns()+150000000ULL;queue_count++;
    return AMR_OK;
}
void state_snapshot_read(state_snapshot_t *out)
{
    memset(out,0,sizeof(*out));out->safety.sampled=out->safety.io_valid=true;
    out->safety.stamp=sample_stamp;
}
int rotate_native_start(rcl_node_t *node,int configured)
{
    memset(&runtime,0,sizeof(runtime));active=false;ready=configured!=0;queue_head=queue_count=0;
    runtime.action.boot_generation=7;runtime.action.phase=MECHANISM_UNHOMED;
    runtime.feedback.stopped_confirmed=runtime.feedback.holding_verified=true;
    if(!amr_rotate_ros_action_init(node)){return 1;}
    amr_rotate_ros_action_start(epoch_ns());return 0;
}
int rotate_native_tick(void)
{
    const uint64_t now=monotonic_ns();sample_stamp=(uint32_t)(now/1000000)*1000u;
    return amr_rotate_ros_action_tick(sample_stamp,epoch_ns(),(uint32_t)(now/1000000))?0:1;
}
void rotate_native_stop(rcl_node_t *node){amr_rotate_ros_action_fini(node);}
