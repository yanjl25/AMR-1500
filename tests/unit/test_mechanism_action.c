#include "mechanism_action.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
/* Explicit simulated plant parameters, not approved board calibration. */
static const mechanism_action_config_t config={.calibrated=true,.home_active_edge=true,
    .minimum=0,.maximum=72000,.zero_offset=0,.max_speed=10000,
    .acceleration=10000,.deceleration=10000,.home_fast_speed=2000,
    .home_fine_speed=500,.home_exit_speed=1000,.home_max_travel=72000,
    .home_exit_max_travel=5000,.home_fine_max_travel=5000,
    .position_tolerance=100,.position_stop_window=100,.home_tolerance=50,.standstill_speed=10,
    .feedback_ttl_us=100000,.home_stage_timeout_us=60000000,.stop_timeout_us=2000000,
    .home_exit_timeout_us=20000000,.home_fine_timeout_us=20000000,
    .debounce_us=20000,.settle_us=30000};
static mechanism_action_feedback_t fb;
static uint32_t now;
static void reset(mechanism_action_t *c,int64_t pos)
{
    now=1000000;memset(&fb,0,sizeof(fb));fb.boot_generation=7;
    fb.position_valid=fb.zero_sensor_valid=fb.lower_valid=fb.upper_valid=true;
    fb.stopped_confirmed=fb.holding_verified=true;fb.position=pos;fb.sampled_at=now;
    assert(amr_mechanism_action_init(c,MECHANISM_LIFT,&config,7,now)==AMR_OK);
}
static mechanism_action_request_t request(mechanism_op_t op,uint32_t id,int64_t target)
{
    return (mechanism_action_request_t){.op=op,.action_id=id,.boot_generation=7,
        .target=target,.speed_limit=10000,.accepted_at=now,.timeout_us=120000000};
}
static void tick(mechanism_action_t *c)
{
    /* Ideal velocity following with zero-command immediate standstill. */
    fb.velocity=c->status.velocity_intent;fb.position+=fb.velocity/100;
    fb.zero_active=fb.lower_active=fb.position<=0;
    fb.upper_active=fb.position>=72000;
    fb.stopped_confirmed=fb.velocity==0;fb.sampled_at=now+=10000;
    (void)amr_mechanism_action_step(c,&fb,true,now);
}
static void home(mechanism_action_t *c)
{
    mechanism_action_request_t r=request(MECHANISM_HOME,1,0);
    assert(amr_mechanism_action_submit(c,&r,&fb,true,now)==AMR_OK);
    for(unsigned i=0;i<12000 && c->status.result==MECHANISM_ACCEPTED;i++){tick(c);}
    assert(c->status.result==MECHANISM_SUCCEEDED && c->status.homed && c->status.position_valid);
}
static void basic_home_and_position(void)
{
    mechanism_action_t c;reset(&c,10000);
    mechanism_action_request_t r=request(MECHANISM_POSITION,2,20000);
    assert(amr_mechanism_action_submit(&c,&r,&fb,true,now)==AMR_ERR_STATE);
    home(&c);
    r=request(MECHANISM_POSITION,2,20000);
    assert(amr_mechanism_action_submit(&c,&r,&fb,true,now)==AMR_OK);
    for(unsigned i=0;i<3000 && c.status.result==MECHANISM_ACCEPTED;i++){tick(&c);}
    assert(c.status.result==MECHANISM_SUCCEEDED && c.status.phase==MECHANISM_IDLE);
    assert(c.status.position>=19900 && c.status.position<=20100);
    assert(c.status.velocity_intent==0 && c.status.stop_requested);
}
static void initial_switch_and_idempotency(void)
{
    mechanism_action_t c;reset(&c,0);fb.zero_active=fb.lower_active=true;
    mechanism_action_request_t r=request(MECHANISM_HOME,1,0);
    assert(amr_mechanism_action_submit(&c,&r,&fb,true,now)==AMR_OK);
    assert(c.status.phase==MECHANISM_HOME_CLEAR);
    tick(&c);uint32_t phase_at=c.phase_at;
    assert(amr_mechanism_action_submit(&c,&r,&fb,true,now)==AMR_OK && c.phase_at==phase_at);
    for(unsigned i=0;i<2000 && c.status.result==MECHANISM_ACCEPTED;i++){tick(&c);}
    assert(c.status.homed && c.status.result==MECHANISM_SUCCEEDED);
    assert(amr_mechanism_action_submit(&c,&r,&fb,true,now)==AMR_OK);
    assert(c.status.phase==MECHANISM_IDLE);
    r.target=1;assert(amr_mechanism_action_submit(&c,&r,&fb,true,now)==AMR_ERR_PARAM);
    assert(c.status.velocity_intent==0 && c.status.stop_requested);
}
static void cancel_requires_verified_stop(void)
{
    mechanism_action_t c;reset(&c,0);fb.zero_active=fb.lower_active=true;home(&c);
    mechanism_action_request_t r=request(MECHANISM_POSITION,2,60000);
    assert(amr_mechanism_action_submit(&c,&r,&fb,true,now)==AMR_OK);
    for(unsigned i=0;i<30;i++){tick(&c);}
    r=request(MECHANISM_CANCEL,3,0);r.cancel_action_id=99;
    assert(amr_mechanism_action_submit(&c,&r,&fb,true,now)==AMR_ERR_STATE);
    r.cancel_action_id=2;assert(amr_mechanism_action_submit(&c,&r,&fb,true,now)==AMR_OK);
    assert(c.status.result==MECHANISM_ACCEPTED && c.status.velocity_intent==0);
    fb.holding_verified=false;
    for(unsigned i=0;i<10;i++){tick(&c);}
    assert(c.status.result==MECHANISM_ACCEPTED);
    fb.holding_verified=true;
    for(unsigned i=0;i<6;i++){tick(&c);}
    assert(c.status.result==MECHANISM_CANCELED && c.status.interrupted_action_id==2);
    assert(c.status.interrupted_result==MECHANISM_CANCELED);
}
static void feedback_safety_and_limits(void)
{
    mechanism_action_t c;reset(&c,10000);
    mechanism_action_request_t r=request(MECHANISM_HOME,1,0);
    assert(amr_mechanism_action_submit(&c,&r,&fb,true,now)==AMR_OK);tick(&c);
    fb.sampled_at=now-100000;
    assert(amr_mechanism_action_step(&c,&fb,true,now)==AMR_ERR_NOT_READY);
    assert(!c.status.homed && c.status.velocity_intent==0);
    reset(&c,10000);r=request(MECHANISM_HOME,1,0);
    assert(amr_mechanism_action_submit(&c,&r,&fb,true,now)==AMR_OK);
    fb.sampled_at=now+=10000;(void)amr_mechanism_action_step(&c,&fb,false,now);
    assert(c.status.reason==MECHANISM_REASON_SAFETY && c.status.velocity_intent==0);
    reset(&c,10000);r=request(MECHANISM_HOME,1,0);
    fb.lower_active=fb.upper_active=true;
    assert(amr_mechanism_action_submit(&c,&r,&fb,true,now)==AMR_ERR_NOT_READY);
}
static void missing_config_and_stop(void)
{
    mechanism_action_t c;reset(&c,10000);
    mechanism_action_config_t bad=config;bad.acceleration=0;
    assert(amr_mechanism_action_init(&c,MECHANISM_LIFT,&bad,7,now)==AMR_ERR_PARAM);
    mechanism_action_request_t r=request(MECHANISM_HOME,1,0);
    assert(amr_mechanism_action_submit(&c,&r,&fb,true,now)==AMR_ERR_PARAM);
    r=request(MECHANISM_STOP,2,0);
    assert(amr_mechanism_action_submit(&c,&r,&fb,false,now)==AMR_OK);
    assert(c.status.velocity_intent==0);
    reset(&c,0);assert(amr_mechanism_action_init(&c,MECHANISM_ROTATE,&config,7,now)==AMR_ERR_PARAM);
}
static void timeout_wrap_generation_and_range(void)
{
    mechanism_action_t c;reset(&c,10000);
    mechanism_action_request_t r=request(MECHANISM_HOME,1,0);r.timeout_us=20000;
    assert(amr_mechanism_action_submit(&c,&r,&fb,true,now)==AMR_OK);tick(&c);tick(&c);
    assert(c.status.reason==MECHANISM_REASON_TIMEOUT && c.status.velocity_intent==0);
    reset(&c,0);now=0xffff0000u;fb.sampled_at=now;c.last_step=now;
    fb.zero_active=fb.lower_active=true;home(&c);assert(c.status.homed);
    r=request(MECHANISM_POSITION,2,72001);
    assert(amr_mechanism_action_submit(&c,&r,&fb,true,now)==AMR_ERR_STATE);
    fb.boot_generation=8;(void)amr_mechanism_action_step(&c,&fb,true,now);
    assert(!c.status.homed && !c.status.position_valid);
}
static void scale_and_fractional_speed(void)
{
    const mechanism_action_scale_t scale={.measured=true,.physical_units_per_rev=5360,
        .counts_per_rev=65536,.velocity_units_per_rpm=17476,.positive_drive_sign=-1};
    int64_t p,v;int32_t drive;
    assert(amr_mechanism_action_feedback_units(&scale,-65536,-1048560,&p,&v)==AMR_OK);
    assert(p==5360 && v==5360);
    assert(amr_mechanism_action_drive_units(&scale,500,&drive)==AMR_OK && drive==-97813);
    assert(amr_mechanism_action_feedback_units(&scale,0,drive,&p,&v)==AMR_OK && v==499);
    assert(amr_mechanism_action_drive_units(&scale,-500,&drive)==AMR_OK && drive==97813);
    assert(amr_mechanism_action_drive_units(&scale,1000000000,&drive)==AMR_ERR_RANGE && drive==0);
    mechanism_action_scale_t bad=scale;bad.measured=false;
    assert(amr_mechanism_action_drive_units(&bad,500,&drive)==AMR_ERR_PARAM && drive==0);
}
static void stuck_sensor_stop_timeout_and_overshoot(void)
{
    mechanism_action_t c;reset(&c,0);fb.zero_active=fb.lower_active=true;
    mechanism_action_request_t r=request(MECHANISM_HOME,1,0);
    assert(amr_mechanism_action_submit(&c,&r,&fb,true,now)==AMR_OK);
    c.config.home_exit_timeout_us=30000;
    /* Real-looking fresh feedback, switch stuck despite exit intention. */
    for(unsigned i=0;i<4;i++){fb.sampled_at=now+=10000;(void)amr_mechanism_action_step(&c,&fb,true,now);}
    assert(c.status.velocity_intent==0 && c.status.reason==MECHANISM_REASON_TRAVEL);
    fb.stopped_confirmed=false;fb.holding_verified=false;
    fb.sampled_at=now+=2000000;(void)amr_mechanism_action_step(&c,&fb,true,now);
    assert(c.status.reason==MECHANISM_REASON_STOP_TIMEOUT && c.status.result!=MECHANISM_SUCCEEDED);
    reset(&c,0);fb.zero_active=fb.lower_active=true;home(&c);
    r=request(MECHANISM_POSITION,2,20000);
    assert(amr_mechanism_action_submit(&c,&r,&fb,true,now)==AMR_OK);
    fb.position=c.origin+20000;fb.zero_active=fb.lower_active=false;
    fb.sampled_at=now+=10000;(void)amr_mechanism_action_step(&c,&fb,true,now);
    assert(c.status.phase==MECHANISM_STOPPING);
    fb.position+=1000;
    for(unsigned i=0;i<6;i++){fb.sampled_at=now+=10000;(void)amr_mechanism_action_step(&c,&fb,true,now);}
    assert(c.status.result==MECHANISM_FAILED && c.status.reason==MECHANISM_REASON_RANGE);
    reset(&c,0);fb.zero_active=fb.lower_active=true;r=request(MECHANISM_HOME,1,0);
    assert(amr_mechanism_action_submit(&c,&r,&fb,true,now)==AMR_OK);
    for(unsigned i=0;i<2000 && !c.establish_origin;i++){tick(&c);}
    assert(c.establish_origin);
    fb.holding_verified=false;
    for(unsigned i=0;i<300;i++){tick(&c);}
    assert(c.status.reason==MECHANISM_REASON_STOP_TIMEOUT && !c.status.homed);
    fb.holding_verified=true;
    for(unsigned i=0;i<6;i++){tick(&c);}
    assert(c.status.result==MECHANISM_FAILED && !c.status.homed && !c.status.position_valid);
}
static void expiration_after_completion_and_independent_contexts(void)
{
    mechanism_action_t c,other;reset(&c,0);fb.zero_active=fb.lower_active=true;
    mechanism_action_request_t r=request(MECHANISM_HOME,1,0);
    assert(amr_mechanism_action_init(&other,MECHANISM_LIFT,&config,9,now)==AMR_OK);
    assert(amr_mechanism_action_submit(&c,&r,&fb,true,now)==AMR_OK);
    for(unsigned i=0;i<2000 && c.status.result==MECHANISM_ACCEPTED;i++){tick(&c);}
    assert(c.status.result==MECHANISM_SUCCEEDED);
    assert(amr_mechanism_action_submit(&c,&r,&fb,true,r.accepted_at+r.timeout_us+1)==AMR_OK);
    assert(c.status.homed && other.status.boot_generation==9 && !other.status.homed);
}
static void user_accuracy_is_not_an_early_stop_window(void)
{
    mechanism_action_t c;reset(&c,0);
    mechanism_action_config_t cfg=config;cfg.position_tolerance=5000;cfg.position_stop_window=500;
    assert(amr_mechanism_action_init(&c,MECHANISM_LIFT,&cfg,7,now)==AMR_OK);
    fb.zero_active=fb.lower_active=true;home(&c);
    mechanism_action_request_t r=request(MECHANISM_POSITION,2,20000);
    assert(amr_mechanism_action_submit(&c,&r,&fb,true,now)==AMR_OK);
    fb.position=c.origin+16000;fb.zero_active=fb.lower_active=false;
    fb.sampled_at=now+=10000;(void)amr_mechanism_action_step(&c,&fb,true,now);
    assert(c.status.phase==MECHANISM_MOVING && c.status.velocity_intent>0);
    for(unsigned i=0;i<3000 && c.status.result==MECHANISM_ACCEPTED;i++){tick(&c);}
    assert(c.status.result==MECHANISM_SUCCEEDED && c.status.position>=19500 && c.status.position<=20500);
    r=request(MECHANISM_POSITION,3,30000);r.op=(mechanism_op_t)-1;
    assert(amr_mechanism_action_submit(&c,&r,&fb,true,now)==AMR_ERR_PARAM);
    assert(c.status.velocity_intent==0);
}
static void feedback_loss_does_not_suspend_stop_deadline(void)
{
    mechanism_action_t c;reset(&c,10000);
    mechanism_action_request_t r=request(MECHANISM_HOME,1,0);
    assert(amr_mechanism_action_submit(&c,&r,&fb,true,now)==AMR_OK);tick(&c);
    fb.position_valid=false;
    (void)amr_mechanism_action_step(&c,&fb,true,now+=10000);
    const uint32_t stopped_at=c.phase_at;
    (void)amr_mechanism_action_step(&c,&fb,true,now=stopped_at+config.stop_timeout_us);
    assert(c.status.reason==MECHANISM_REASON_STOP_TIMEOUT && c.after_result==MECHANISM_FAILED);
    assert(c.status.velocity_intent==0 && !c.status.homed);
    fb.position_valid=true;fb.holding_verified=true;fb.stopped_confirmed=true;
    for(unsigned i=0;i<5;i++){tick(&c);}
    assert(c.status.result==MECHANISM_FAILED && !c.status.homed);
}
static void motion_guard_and_exit_clearance(void)
{
    mechanism_action_t c;reset(&c,10000);
    mechanism_action_config_t guarded=config;
    guarded.motion_guard_enabled=true;guarded.motion_min_speed=500;
    guarded.minimum_progress=50;guarded.reverse_tolerance=100;
    guarded.max_feedback_speed=15000;guarded.startup_grace_us=750000;
    guarded.progress_window_us=1000000;guarded.home_exit_clearance=500;
    assert(amr_mechanism_action_init(&c,MECHANISM_LIFT,&guarded,7,now)==AMR_OK);
    mechanism_action_request_t r=request(MECHANISM_HOME,1,0);
    r.speed_limit=499;assert(amr_mechanism_action_submit(&c,&r,&fb,true,now)==AMR_ERR_RANGE);
    r.speed_limit=10000;assert(amr_mechanism_action_submit(&c,&r,&fb,true,now)==AMR_OK);
    /* Fresh but stalled encoder must not wait for the 60-second seek timeout. */
    for(unsigned i=0;i<110 && c.status.reason==MECHANISM_REASON_NONE;i++){
        fb.sampled_at=now+=10000;(void)amr_mechanism_action_step(&c,&fb,true,now);
    }
    assert(c.status.reason==MECHANISM_REASON_NO_PROGRESS && c.status.velocity_intent==0);
    reset(&c,10000);assert(amr_mechanism_action_init(&c,MECHANISM_LIFT,&guarded,7,now)==AMR_OK);
    r=request(MECHANISM_HOME,1,0);assert(amr_mechanism_action_submit(&c,&r,&fb,true,now)==AMR_OK);
    tick(&c);tick(&c); /* Seed downward progress. */
    fb.position=c.progress_peak*c.progress_direction+101;
    fb.sampled_at=now+=10000;(void)amr_mechanism_action_step(&c,&fb,true,now);
    assert(c.status.reason==MECHANISM_REASON_REVERSE && c.status.velocity_intent==0);
    reset(&c,10000);assert(amr_mechanism_action_init(&c,MECHANISM_LIFT,&guarded,7,now)==AMR_OK);
    r=request(MECHANISM_HOME,1,0);assert(amr_mechanism_action_submit(&c,&r,&fb,true,now)==AMR_OK);
    fb.velocity=15001;fb.sampled_at=now+=10000;
    (void)amr_mechanism_action_step(&c,&fb,true,now);
    assert(c.status.reason==MECHANISM_REASON_OVERSPEED && c.status.velocity_intent==0);
    reset(&c,0);assert(amr_mechanism_action_init(&c,MECHANISM_LIFT,&guarded,7,now)==AMR_OK);
    fb.zero_active=fb.lower_active=true;
    home(&c); /* Includes a 500-um exit after release; nominal guards pass. */
    assert(c.status.homed);
}
static void link_stop_preserves_reference(void)
{
    mechanism_action_t c;reset(&c,0);fb.zero_active=fb.lower_active=true;home(&c);
    const int64_t origin=c.origin;
    mechanism_action_request_t r=request(MECHANISM_POSITION,2,60000);
    assert(amr_mechanism_action_submit(&c,&r,&fb,true,now)==AMR_OK);
    for(unsigned i=0;i<30;i++){tick(&c);}
    for(unsigned i=0;i<100;i++){
        fb.velocity=0;fb.stopped_confirmed=true;fb.sampled_at=now+=10000;
        amr_mechanism_action_link_stop(&c,&fb,now);
        assert(c.status.velocity_intent==0 && c.status.homed && c.origin==origin);
    }
    assert(c.status.phase==MECHANISM_IDLE && c.status.result==MECHANISM_CANCELED);
    for(unsigned i=0;i<10;i++){tick(&c);assert(c.status.velocity_intent==0);}
    /* A real interlock still invalidates the reference, even after link pause. */
    fb.sampled_at=now+=10000;amr_mechanism_action_step(&c,&fb,false,now);
    assert(!c.status.homed && c.status.reason==MECHANISM_REASON_SAFETY);
}
int main(void)
{
    basic_home_and_position();initial_switch_and_idempotency();cancel_requires_verified_stop();
    feedback_safety_and_limits();missing_config_and_stop();timeout_wrap_generation_and_range();
    scale_and_fractional_speed();stuck_sensor_stop_timeout_and_overshoot();
    expiration_after_completion_and_independent_contexts();
    user_accuracy_is_not_an_early_stop_window();
    feedback_loss_does_not_suspend_stop_deadline();
    motion_guard_and_exit_clearance();
    link_stop_preserves_reference();
    puts("PASS: simulated lift HOME/POSITION/CANCEL/STOP, bounds, freshness, identity and wrap; no hardware acceptance");
    return 0;
}
