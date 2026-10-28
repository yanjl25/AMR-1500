#include "lift_lower_home_bench.h"
#include <assert.h>
#include <stdio.h>
static lift_lower_home_bench_t h;
static lift_jog_feedback_t f;
static amr_time_us_t now;
static uint32_t sequence,ticks;
static int32_t origin;
static void sample(void)
{f.feedback_at=now-1000u;f.target_at=now-500u;}
static void tick(uint32_t elapsed,bool beat)
{
    now+=elapsed;sample();
    const lift_jog_request_t request={beat?++sequence:0u,17u,2u,now};
    amr_lift_lower_home_step(&h,&f,beat?&request:NULL,now);
    amr_lift_lower_home_report(&h,h.common.target,AMR_OK,now);
}
static int32_t progress(void){return (int32_t)((uint32_t)f.position-(uint32_t)origin);}
static void sensors(void)
{
    f.upper=progress()<=1000;f.lower=progress()>=880000;
    f.down_allowed=!f.lower;f.up_allowed=!f.upper;
}
static void setup(amr_time_us_t time,int32_t position)
{
    now=time;origin=position;sequence=ticks=0;
    amr_lift_lower_home_init(&h,17u,now);
    f=(lift_jog_feedback_t){.position=position,.device_ok=true,.feedback_fresh=true,
        .target_fresh=true,.safety_ok=true,.agent=true};sensors();
    for(unsigned i=0;i<25;i++){tick(10000u,false);}assert(h.common.ready);
    now+=10000u;sample();const lift_jog_request_t request={++sequence,17u,1u,now};
    amr_lift_lower_home_step(&h,&f,&request,now);
    amr_lift_lower_home_report(&h,h.common.target,AMR_OK,now);
    assert(h.common.phase==LJ_MOVING && h.common.target==LIFT_JOG_RAW_TARGET);
}
static void model(void)
{
    const int32_t target=h.common.target;
    const int32_t step=target==LIFT_JOG_RAW_TARGET?122:(target>0?61:(target<0?-61:0));
    f.position=(int32_t)((uint32_t)f.position+(uint32_t)step);
    f.velocity=f.target=target;sensors();tick(10000u,(ticks++%8u)==0u);
}
static void reach_stage(lift_home_stage_t stage,lift_jog_phase_t phase)
{
    for(unsigned i=0;i<12500u && !(h.stage==stage && h.common.phase==phase);i++){
        assert(h.common.reason==LJ_NONE);model();
    }
    assert(h.stage==stage && h.common.phase==phase);
}
static void repeat_setup(amr_time_us_t base)
{
    now=base;origin=1000;sequence=ticks=0;
    amr_lift_lower_repeat_init(&h,17u,now);
    f=(lift_jog_feedback_t){.position=881000,.device_ok=true,.feedback_fresh=true,
        .target_fresh=true,.safety_ok=true,.agent=true};sensors();
    for(unsigned i=0;i<25;i++){tick(10000u,false);}assert(h.common.ready);
    now+=10000u;sample();const lift_jog_request_t r={++sequence,17u,1u,now};
    amr_lift_lower_home_step(&h,&f,&r,now);
    amr_lift_lower_home_report(&h,h.common.target,AMR_OK,now);
}
int main(void)
{
    setup(1000000u,1000);reach_stage(LHB_COMPLETE,LJ_DONE);
    assert(h.common.stopped_confirmed && h.common.powered_hold_observed);
    assert(h.first_edge_seen && h.exit_edge_seen && h.fine_edge_seen);
    assert(h.exit_edge<h.first_edge && h.fine_edge-h.first_edge<100);
    assert(h.common.target==0 && f.lower);
    const int32_t end=f.position;
    now+=10000u;sample();const lift_jog_request_t again={++sequence,17u,1u,now};
    amr_lift_lower_home_step(&h,&f,&again,now);
    assert(h.common.phase==LJ_DONE && f.position==end && h.common.target==0);

    setup(UINT32_MAX-500000u,INT32_MAX-100000);reach_stage(LHB_COMPLETE,LJ_DONE);
    assert(h.common.powered_hold_observed && h.first_edge_seen && h.fine_edge_seen);

    setup(1000000u,1000);f.lower=true;f.upper=false;f.down_allowed=false;
    tick(10000u,true);assert(h.common.phase==LJ_STOPPING && h.common.reason==LJ_TRAVEL);
    setup(1000000u,1000);f.position=origin+1039291;f.upper=false;
    tick(10000u,true);assert(h.common.reason==LJ_TRAVEL && h.common.target==0);
    setup(1000000u,1000);f.position=origin+40000;f.upper=true;
    tick(10000u,true);assert(h.common.reason==LJ_SAFETY && h.common.target==0);
    setup(1000000u,1000);f.velocity=-19564;tick(10000u,true);
    assert(h.common.reason==LJ_REVERSE);

    setup(1000000u,1000);
    for(unsigned i=0;i<9100u && h.common.phase==LJ_MOVING;i++){
        f.position+=60;f.velocity=f.target=LIFT_JOG_RAW_TARGET;sensors();tick(10000u,i%8u==0u);
    }
    assert(h.common.reason==LJ_NO_PROGRESS && h.common.target==0);

    setup(1000000u,1000);for(unsigned i=0;i<500;i++){model();}
    f.velocity=0;
    for(unsigned i=0;i<110 && h.common.phase==LJ_MOVING;i++){tick(10000u,i%8u==0u);}
    assert(h.common.reason==LJ_NO_PROGRESS && h.common.target==0);

    setup(1000000u,1000);reach_stage(LHB_SEEK,LJ_HOLDING);
    f.velocity=f.target=0;tick(400000u,false);
    assert(h.common.reason==LJ_TTL && h.stage==LHB_SEEK && h.common.target==0);

    setup(1000000u,1000);reach_stage(LHB_SEEK,LJ_HOLDING);
    f.safety_ok=false;tick(10000u,true);
    assert(h.common.reason==LJ_SAFETY && h.common.target==0);

    setup(1000000u,1000);reach_stage(LHB_BACKOFF,LJ_MOVING);
    assert(h.stage_pending && h.common.target==0);
    f.up_allowed=false;tick(10000u,true);
    assert(h.common.reason==LJ_SAFETY && h.common.target==0);

    setup(1000000u,1000);reach_stage(LHB_FINE,LJ_MOVING);
    f.feedback_fresh=false;tick(10000u,true);
    assert(h.common.reason==LJ_FEEDBACK && h.common.target==0);

    setup(1000000u,1000);reach_stage(LHB_FINE,LJ_MOVING);
    f.position=h.first_edge+6114;f.lower=true;f.down_allowed=false;
    tick(10000u,true);assert(h.common.reason==LJ_TRAVEL && h.common.target==0);

    setup(1000000u,1000);reach_stage(LHB_FINE,LJ_HOLDING);
    f.velocity=f.target=0;f.position+=1224;tick(10000u,true);
    assert(h.common.reason==LJ_DRIFT && !h.common.powered_hold_observed);

    setup(1000000u,1000);f.agent=false;tick(10000u,true);
    assert(h.common.reason==LJ_AGENT);
    f.velocity=f.target=1;tick(2100000u,false);
    assert(h.common.phase==LJ_FAULT && h.common.reason==LJ_STOP_TIMEOUT && !h.common.stopped_confirmed);

    /* Start at the already active lower limit; execute exactly three fine edges. */
    now=1000000u;origin=1000;sequence=ticks=0;
    amr_lift_lower_repeat_init(&h,17u,now);
    f=(lift_jog_feedback_t){.position=881000,.device_ok=true,.feedback_fresh=true,
        .target_fresh=true,.safety_ok=true,.agent=true};sensors();
    for(unsigned i=0;i<25;i++){tick(10000u,false);}assert(h.common.ready);
    now+=10000u;sample();const lift_jog_request_t repeat_start={++sequence,17u,1u,now};
    amr_lift_lower_home_step(&h,&f,&repeat_start,now);
    amr_lift_lower_home_report(&h,h.common.target,AMR_OK,now);
    assert(h.stage==LHB_BACKOFF && h.common.target==LIFT_JOG_RETURN_RAW_TARGET);
    reach_stage(LHB_COMPLETE,LJ_DONE);
    assert(h.cycle_count==3 && h.common.powered_hold_observed);
    for(unsigned i=0;i<3;i++){assert(h.fine_edges[i]>=881000 && h.fine_edges[i]<881100);}
    for(unsigned i=0;i<100;i++){model();}assert(h.cycle_count==3 && h.common.target==0);
    amr_lift_lower_repeat_init(&h,17u,now);sequence=0;f.velocity=f.target=0;
    for(unsigned i=0;i<25;i++){tick(10000u,false);}assert(h.common.ready);
    now+=10000u;sample();const lift_jog_request_t abort_repeat_start={++sequence,17u,1u,now};
    amr_lift_lower_home_step(&h,&f,&abort_repeat_start,now);
    amr_lift_lower_home_report(&h,h.common.target,AMR_OK,now);
    for(unsigned i=0;i<6000u && h.cycle_count<1u;i++){model();}
    assert(h.cycle_count==1u);f.agent=false;tick(10000u,true);
    assert(h.common.target==0 && h.common.reason==LJ_AGENT);
    for(unsigned i=0;i<100;i++){model();}
    assert(h.cycle_count==1u && h.common.phase==LJ_FAULT && h.common.target==0);

    repeat_setup(1000000u);reach_stage(LHB_FINE,LJ_HOLDING);
    f.target=0;f.velocity=3584;f.position-=1;
    for(unsigned i=0;i<5;i++){tick(10000u,true);}
    assert(h.common.phase==LJ_HOLDING && h.common.reason==LJ_NONE && h.cycle_count==0);
    f.velocity=0;
    for(unsigned i=0;i<490;i++){tick(10000u,true);}
    assert(h.cycle_count==0 && !h.common.powered_hold_observed);
    for(unsigned i=0;i<20;i++){tick(10000u,true);}
    assert(h.cycle_count==1 && h.stage==LHB_BACKOFF);

    repeat_setup(UINT32_MAX-4000000u);reach_stage(LHB_FINE,LJ_HOLDING);
    f.target=0;f.velocity=3584;
    for(unsigned i=0;i<12 && h.common.phase==LJ_HOLDING;i++){tick(10000u,true);}
    assert(h.common.phase==LJ_STOPPING && h.common.reason==LJ_DRIFT);

    repeat_setup(1000000u);reach_stage(LHB_FINE,LJ_HOLDING);
    f.target=0;f.velocity=19564;tick(10000u,true);
    assert(h.common.reason==LJ_DRIFT && h.common.target==0);
    repeat_setup(1000000u);reach_stage(LHB_FINE,LJ_HOLDING);
    f.target=0;f.velocity=3584;f.position+=1224;tick(10000u,true);
    assert(h.common.reason==LJ_DRIFT && h.common.target==0);
    repeat_setup(1000000u);reach_stage(LHB_FINE,LJ_HOLDING);
    f.velocity=0;f.target=1;tick(10000u,true);
    assert(h.common.reason==LJ_DRIFT);
    repeat_setup(1000000u);reach_stage(LHB_FINE,LJ_HOLDING);
    f.feedback_fresh=false;tick(10000u,true);assert(h.common.reason==LJ_FEEDBACK);
    setup(1000000u,1000);reach_stage(LHB_FINE,LJ_HOLDING);
    f.velocity=3584;f.target=0;tick(10000u,true);assert(h.common.reason==LJ_DRIFT);
    puts("lower home bench: seek/backoff/fine, zero barrier, live TTL, bounds, sensors, hold and wrap passed");
    return 0;
}
