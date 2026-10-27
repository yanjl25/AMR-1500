#include "lift_jog_board.h"
#include "lift_jog_bench.h"
#if AMR_LIFT_JOG_LOWER_HOME
#include "lift_lower_home_bench.h"
#endif
#include <string.h>
/* The host may write ONLY this mailbox in the reviewed jog-bench image.
 * Clear commit, write cookie/operation/stamp, commit sequence LAST.
 * Local marker only, not a persistent or cryptographic boot nonce. */
typedef struct {uint32_t commit,cookie,operation,stamp;} jog_mailbox_t;
volatile jog_mailbox_t amr_lift_jog_mailbox;
typedef struct {
    uint32_t version,cookie,now_us,phase,reason,ready,attempted,sequence;
    int32_t desired_target,position,velocity,target,start_position,stop_position;
    int32_t hold_min,hold_max,submitted_target,output_rc;
    uint32_t stopped,powered_hold_observed,flags,trace_count,trace_dropped;
} jog_view_t;
volatile jog_view_t amr_lift_jog_view;
typedef struct {uint32_t now_us;int32_t position,velocity,target;uint32_t phase;int32_t output_rc;} jog_trace_t;
/* CPU-only samples in CCM; no DMA, no allocation, no overwrite. */
jog_trace_t amr_lift_jog_trace[512] __attribute__((section(".ccmram"),aligned(8)));
#if AMR_LIFT_JOG_LOWER_HOME
static lift_lower_home_bench_t s_home;
#define s_jog (s_home.common)
typedef struct {
    uint32_t version,stage,first_edge_seen,exit_edge_seen,fine_edge_seen;
    int32_t stage_position,first_edge,exit_edge,fine_edge;
    uint32_t repeat_lower,cycle_count;
    int32_t fine_edges[3];
} home_probe_view_t;
volatile home_probe_view_t amr_lift_home_probe_view;
#else
static lift_jog_bench_t s_jog;
#endif
static lift_jog_feedback_t s_feedback;
static uint32_t s_trace_count,s_trace_dropped;
static amr_time_us_t s_trace_at;
static bool s_terminal_recorded;
static uint32_t s_last_trace_phase;
#if AMR_LIFT_JOG_HOLD_DIAG
typedef struct {
    uint32_t now_us,feedback_at,target_at;
    int32_t position,velocity,target;
    uint32_t phase,flags;
} hold_sample_t;
hold_sample_t amr_lift_jog_hold_trace[96] __attribute__((section(".ccmram"),aligned(8)));
typedef struct {uint32_t version,enabled,head,count,total,capacity,frozen;} hold_view_t;
volatile hold_view_t amr_lift_jog_hold_view;
static bool s_hold_recording;
static void hold_sample(amr_time_us_t now)
{
    const bool terminal=s_jog.phase==LJ_DONE || s_jog.phase==LJ_FAULT;
    if(amr_lift_jog_hold_view.frozen){return;}
    amr_lift_jog_hold_view.enabled=1u;amr_lift_jog_hold_view.capacity=96u;
    if(s_jog.phase==LJ_HOLDING){s_hold_recording=true;}
    if(!s_hold_recording){return;}
    amr_lift_jog_hold_view.version++;
    const uint32_t head=amr_lift_jog_hold_view.head;
    amr_lift_jog_hold_trace[head]=(hold_sample_t){now,s_feedback.feedback_at,
        s_feedback.target_at,s_feedback.position,s_feedback.velocity,s_feedback.target,
        (uint32_t)s_jog.phase|((uint32_t)s_home.stage<<8),amr_lift_jog_view.flags};
    amr_lift_jog_hold_view.head=(head+1u)%96u;
    if(amr_lift_jog_hold_view.count<96u){amr_lift_jog_hold_view.count++;}
    amr_lift_jog_hold_view.total++;
    if(terminal){amr_lift_jog_hold_view.frozen=1u;}
    amr_lift_jog_hold_view.version++;
}
#endif
static bool fresh(amr_time_us_t now,amr_time_us_t stamp,uint32_t ttl)
{return amr_time_reached(now,stamp) && amr_time_diff(now,stamp)<ttl;}
static void publish(amr_time_us_t now)
{
    amr_lift_jog_view.version++;
    amr_lift_jog_view.cookie=s_jog.cookie;amr_lift_jog_view.now_us=now;
    amr_lift_jog_view.phase=(uint32_t)s_jog.phase;amr_lift_jog_view.reason=(uint32_t)s_jog.reason;
    amr_lift_jog_view.ready=s_jog.ready;amr_lift_jog_view.attempted=s_jog.attempted;
    amr_lift_jog_view.sequence=s_jog.last_sequence;
    amr_lift_jog_view.desired_target=s_jog.target;
    amr_lift_jog_view.position=s_feedback.position;amr_lift_jog_view.velocity=s_feedback.velocity;
    amr_lift_jog_view.target=s_feedback.target;
    amr_lift_jog_view.start_position=s_jog.start_position;amr_lift_jog_view.stop_position=s_jog.stop_position;
    amr_lift_jog_view.hold_min=s_jog.hold_min;amr_lift_jog_view.hold_max=s_jog.hold_max;
    amr_lift_jog_view.submitted_target=s_jog.last_submitted;amr_lift_jog_view.output_rc=s_jog.output_rc;
    amr_lift_jog_view.stopped=s_jog.stopped_confirmed;
    amr_lift_jog_view.powered_hold_observed=s_jog.powered_hold_observed;
    amr_lift_jog_view.flags=(s_feedback.safety_ok?1u:0u)|(s_feedback.agent?2u:0u)|
        (s_feedback.device_ok?4u:0u)|(s_feedback.feedback_fresh?8u:0u)|
        (s_feedback.target_fresh?16u:0u)|
        ((
#if AMR_LIFT_JOG_LOWER_HOME
        s_home.stage==LHB_BACKOFF?
#else
        s_jog.return_upper?
#endif
        s_feedback.up_allowed:s_feedback.down_allowed)?32u:0u)|
        (s_feedback.upper?64u:0u)|(s_feedback.lower?128u:0u)|(s_jog.return_upper?256u:0u);
#if AMR_LIFT_JOG_LOWER_HOME
    amr_lift_jog_view.flags|=512u;
    if(s_home.repeat_lower){amr_lift_jog_view.flags|=1024u;}
    amr_lift_home_probe_view.version++;
    amr_lift_home_probe_view.stage=(uint32_t)s_home.stage;
    amr_lift_home_probe_view.first_edge_seen=s_home.first_edge_seen;
    amr_lift_home_probe_view.exit_edge_seen=s_home.exit_edge_seen;
    amr_lift_home_probe_view.fine_edge_seen=s_home.fine_edge_seen;
    amr_lift_home_probe_view.stage_position=s_home.stage_position;
    amr_lift_home_probe_view.first_edge=s_home.first_edge;
    amr_lift_home_probe_view.exit_edge=s_home.exit_edge;
    amr_lift_home_probe_view.fine_edge=s_home.fine_edge;
    amr_lift_home_probe_view.repeat_lower=s_home.repeat_lower;
    amr_lift_home_probe_view.cycle_count=s_home.cycle_count;
    for(unsigned i=0;i<3u;i++){amr_lift_home_probe_view.fine_edges[i]=s_home.fine_edges[i];}
    amr_lift_home_probe_view.version++;
#endif
    amr_lift_jog_view.trace_count=s_trace_count;amr_lift_jog_view.trace_dropped=s_trace_dropped;
    amr_lift_jog_view.version++;
}
int32_t amr_lift_jog_board_step(const amr_motor_status_t *m,const state_safety_t *s,
    bool allowed,bool down,bool up,bool agent,amr_time_us_t now)
{
    if(s_jog.cookie==0u){
#if AMR_LIFT_JOG_LOWER_HOME
#if AMR_LIFT_JOG_LOWER_REPEAT
        amr_lift_lower_repeat_init(&s_home,now|1u,now);
#else
        amr_lift_lower_home_init(&s_home,now|1u,now);
#endif
#elif AMR_LIFT_JOG_RETURN_UPPER
        amr_lift_jog_init_return_upper(&s_jog,now|1u,now);
#else
        amr_lift_jog_init(&s_jog,now|1u,now);
#endif
    }
    memset(&s_feedback,0,sizeof(s_feedback));
    s_feedback.position=m->position_inc;s_feedback.velocity=m->velocity;s_feedback.target=m->target_cmd;
    s_feedback.feedback_at=m->last_fb;s_feedback.target_at=m->last_target_cmd;
    s_feedback.feedback_fresh=m->fb_seen && fresh(now,m->last_fb,100000u);
    s_feedback.target_fresh=m->target_cmd_seen && fresh(now,m->last_target_cmd,100000u);
    s_feedback.device_ok=m->online && m->state==AMR_MOTOR_ST_READY && m->sw_seen &&
        fresh(now,m->last_sw,1500000u) && fresh(now,m->last_alive,AMR_MOTOR_ALIVE_TIMEOUT_US) &&
        m->mode_actual==3 && (m->status_word&0x006fu)==0x0027u && m->faults==0u;
    const bool io=s->sampled && s->io_valid && fresh(now,s->stamp,100000u);
    s_feedback.safety_ok=io && allowed &&
        !s->estop && !s->bumper_front && !s->bumper_rear && !s->bms_offline;
    s_feedback.down_allowed=io && down;s_feedback.up_allowed=io && up;
    s_feedback.upper=(s->di_bits&1u)!=0u;
    s_feedback.lower=(s->di_bits&2u)!=0u;s_feedback.agent=agent;
    const uint32_t first=amr_lift_jog_mailbox.commit;
    const lift_jog_request_t request={first,amr_lift_jog_mailbox.cookie,
        amr_lift_jog_mailbox.operation,amr_lift_jog_mailbox.stamp};
    const uint32_t last=amr_lift_jog_mailbox.commit;
#if AMR_LIFT_JOG_LOWER_HOME
    amr_lift_lower_home_step(&s_home,&s_feedback,first!=0u && first==last?&request:NULL,now);
#else
    amr_lift_jog_step(&s_jog,&s_feedback,first!=0u && first==last?&request:NULL,now);
#endif
    publish(now);return s_jog.target;
}
bool amr_lift_jog_board_need_stop(void){return s_jog.begin_stop;}
bool amr_lift_jog_board_report(int32_t target,amr_rc_t rc,amr_time_us_t now)
{
    const bool was_moving=s_jog.phase==LJ_MOVING;
#if AMR_LIFT_JOG_LOWER_HOME
    amr_lift_lower_home_report(&s_home,target,rc,now);
    const uint32_t trace_phase=(uint32_t)s_jog.phase|((uint32_t)s_home.stage<<8);
    const uint32_t interval=250000u;
#else
    amr_lift_jog_report(&s_jog,target,rc,now);
    const uint32_t trace_phase=(uint32_t)s_jog.phase;
    const uint32_t interval=25000u;
#endif
    const bool terminal=s_jog.phase==LJ_DONE || s_jog.phase==LJ_FAULT;
    if(s_jog.attempted && !s_terminal_recorded &&
       (amr_time_diff(now,s_trace_at)>=interval || trace_phase!=s_last_trace_phase || terminal)){
        if(s_trace_count<512u){
            amr_lift_jog_trace[s_trace_count++]=(jog_trace_t){now,s_feedback.position,
                s_feedback.velocity,s_feedback.target,trace_phase,(int32_t)rc};
        }else{s_trace_dropped++;}
        s_trace_at=now;s_last_trace_phase=trace_phase;if(terminal){s_terminal_recorded=true;}
    }
    publish(now);
#if AMR_LIFT_JOG_HOLD_DIAG
    hold_sample(now);
#endif
    return was_moving && s_jog.begin_stop;
}
