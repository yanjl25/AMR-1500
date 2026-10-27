#include "lift_jog_bench.h"
#include <assert.h>
#include <stdio.h>
static lift_jog_bench_t c;
static lift_jog_feedback_t f;
static amr_time_us_t now;
static uint32_t sequence;
static void sample(void)
{f.feedback_at=now-1000u;f.target_at=now-500u;}
static void tick(uint32_t elapsed,const lift_jog_request_t *request)
{now+=elapsed;sample();amr_lift_jog_step(&c,&f,request,now);amr_lift_jog_report(&c,c.target,AMR_OK,now);}
static void reset(amr_time_us_t base)
{
    now=base;sequence=0;amr_lift_jog_init(&c,17u,now);
    f=(lift_jog_feedback_t){.position=100000,.device_ok=true,.feedback_fresh=true,
        .target_fresh=true,.safety_ok=true,.down_allowed=true,.upper=true,.agent=true};
    for(unsigned i=0;i<25;i++){tick(10000,NULL);}assert(c.ready);
}
static void command(unsigned op)
{
    const lift_jog_request_t request={++sequence,17u,op,now+10000u};tick(10000u,&request);
}
static void start(void){command(1u);assert(c.phase==LJ_MOVING && c.target==LIFT_JOG_RAW_TARGET);}
static void move_then_stop(void)
{
    for(unsigned i=0;i<220 && c.phase==LJ_MOVING;i++){
        f.position+=122;f.velocity=LIFT_JOG_RAW_TARGET;f.target=LIFT_JOG_RAW_TARGET;
        if(i%8==0){command(2u);}else{tick(10000u,NULL);}
    }
    assert(c.phase==LJ_STOPPING && c.target==0);
}
static void prove_stop(void)
{
    f.velocity=f.target=0;
    for(unsigned i=0;i<24;i++){tick(10000u,NULL);}
    assert(c.stopped_confirmed);
}
static void return_ready(void)
{
    reset(1000000u);amr_lift_jog_init_return_upper(&c,17u,now);
    f.upper=false;f.up_allowed=true;
    for(unsigned i=0;i<25;i++){tick(10000u,NULL);}assert(c.ready);
    command(1u);assert(c.phase==LJ_MOVING && c.target==LIFT_JOG_RETURN_RAW_TARGET);
}
static void return_move(unsigned iterations,bool edge)
{
    for(unsigned i=0;i<iterations && c.phase==LJ_MOVING;i++){
        f.position-=61;f.velocity=f.target=LIFT_JOG_RETURN_RAW_TARGET;
        if(edge && i==390u){f.upper=true;f.up_allowed=false;}
        if(i%8u==0u){command(2u);}else{tick(10000u,NULL);}
    }
}
int main(void)
{
    reset(1000000u);start();move_then_stop();prove_stop();assert(c.phase==LJ_HOLDING);
    for(unsigned i=0;i<510;i++){tick(10000u,NULL);}assert(c.phase==LJ_DONE && c.powered_hold_observed);
    const amr_time_us_t first=c.started_at;command(1u);assert(c.phase==LJ_DONE && c.target==0 && c.started_at==first);

    reset(1000000u);start();
    for(unsigned i=0;i<31;i++){
        f.position+=122;
        const lift_jog_request_t duplicate={1u,17u,1u,now+10000u};tick(10000u,&duplicate);
    }
    assert(c.phase==LJ_STOPPING && c.reason==LJ_TTL && c.target==0);prove_stop();assert(c.phase==LJ_FAULT);

    reset(1000000u);
    const lift_jog_request_t bad={1u,99u,1u,now+10000u};tick(10000u,&bad);assert(c.phase==LJ_IDLE && c.target==0);
    const lift_jog_request_t future={2u,17u,1u,now+1000000u};tick(10000u,&future);assert(c.phase==LJ_IDLE);
    sequence=2u;f.upper=false;command(1u);assert(c.phase==LJ_FAULT && c.reason==LJ_GATE && !c.powered_hold_observed);

    for(unsigned failure=0;failure<5;failure++){
        reset(1000000u);start();
        if(failure==0){f.safety_ok=false;}
        if(failure==1){f.feedback_fresh=false;}
        if(failure==2){f.agent=false;}
        if(failure==3){f.lower=true;}
        if(failure==4){f.target_fresh=false;}
        tick(10000,NULL);assert(c.phase==LJ_STOPPING && c.target==0);
    }
    reset(1000000u);start();f.position=c.start_position+LIFT_JOG_MAX_COUNTS+1;
    tick(10000,NULL);assert(c.reason==LJ_TRAVEL && c.target==0);
    reset(1000000u);start();f.position=c.start_position-LIFT_JOG_HOLD_WINDOW-1;
    tick(10000,NULL);assert(c.reason==LJ_REVERSE && c.target==0);
    reset(1000000u);start();f.velocity=2*LIFT_JOG_RAW_TARGET+1;
    tick(10000,NULL);assert(c.reason==LJ_SPEED && c.target==0);

    reset(1000000u);start();amr_lift_jog_report(&c,LIFT_JOG_RAW_TARGET,AMR_ERR_IO,now);
    assert(c.phase==LJ_STOPPING && c.reason==LJ_OUTPUT);
    reset(1000000u);start();
    for(unsigned i=0;i<25 && c.phase==LJ_MOVING;i++){
        now+=10000;sample();amr_lift_jog_step(&c,&f,NULL,now);
        amr_lift_jog_report(&c,LIFT_JOG_RAW_TARGET,AMR_ERR_BUSY,now);
    }
    assert(c.phase==LJ_STOPPING && c.reason==LJ_OUTPUT);

    reset(1000000u);start();command(3u);assert(c.phase==LJ_STOPPING);
    f.target=1;tick(2100000u,NULL);assert(c.phase==LJ_FAULT && c.reason==LJ_STOP_TIMEOUT && !c.stopped_confirmed);
    reset(1000000u);start();move_then_stop();prove_stop();
    f.position+=LIFT_JOG_HOLD_WINDOW+1;tick(10000,NULL);
    assert(c.phase==LJ_STOPPING && c.reason==LJ_DRIFT && !c.powered_hold_observed);

    reset(UINT32_MAX-500000u);start();move_then_stop();prove_stop();
    for(unsigned i=0;i<510;i++){tick(10000u,NULL);}assert(c.phase==LJ_DONE && c.powered_hold_observed);
    return_ready();return_move(420u,true);
    assert(c.phase==LJ_STOPPING && c.reason==LJ_NONE && c.target==0);
    prove_stop();assert(c.phase==LJ_HOLDING);
    for(unsigned i=0;i<510;i++){tick(10000u,NULL);}
    assert(c.phase==LJ_DONE && c.powered_hold_observed);
    command(1u);assert(c.phase==LJ_DONE && c.target==0);

    return_ready();return_move(510u,false);
    assert(c.phase==LJ_STOPPING && c.reason==LJ_NO_PROGRESS && c.target==0);
    prove_stop();assert(c.phase==LJ_FAULT && !c.powered_hold_observed);

    return_ready();f.upper=true;f.up_allowed=false;tick(10000u,NULL);
    assert(c.phase==LJ_STOPPING && c.reason==LJ_NO_PROGRESS);
    return_ready();f.position=c.start_position+LIFT_JOG_HOLD_WINDOW+1;
    tick(10000u,NULL);assert(c.reason==LJ_REVERSE && c.target==0);
    return_ready();f.position=c.start_position-LIFT_JOG_MAX_COUNTS-1;
    tick(10000u,NULL);assert(c.reason==LJ_TRAVEL && c.target==0);

    for(unsigned failure=0;failure<5;failure++){
        return_ready();
        if(failure==0){f.safety_ok=false;f.upper=true;f.up_allowed=false;}
        if(failure==1){f.feedback_fresh=false;}
        if(failure==2){f.agent=false;}
        if(failure==3){f.lower=true;}
        if(failure==4){f.up_allowed=false;}
        tick(10000u,NULL);assert(c.phase==LJ_STOPPING && c.reason!=LJ_NONE && c.target==0);
    }
    return_ready();return_move(420u,true);prove_stop();f.upper=false;f.up_allowed=true;
    tick(10000u,NULL);assert(c.reason==LJ_DRIFT && c.phase==LJ_STOPPING);

    puts("lift_jog_bench: down/upper-return, duration/TTL, single-shot, safety, feedback, stop/hold, bounds and wrap passed");
    return 0;
}
