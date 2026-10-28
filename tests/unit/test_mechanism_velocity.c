#include "mechanism_action.h"
#include "rotate_action.h"
#include "../../config/lift_vehicle_config.h"
#include "../../config/rotate_config.h"
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
static uint32_t now=1000000;
static mechanism_action_t lift;
static mechanism_action_feedback_t f;
static int64_t remainder;
static bool frozen;
static bool measured_ten;
static int64_t top(void){return amr_lift_measured_height.points[5].encoder_um+1000;}
static void lift_tick(bool velocity,int64_t desired,uint32_t generation)
{
    int64_t v=0;assert(amr_mechanism_action_encoder_velocity(&lift,&v)==AMR_OK);
    if(!frozen){const int64_t d=v*10000+remainder;f.position+=d/1000000;remainder=d%1000000;}
    f.velocity=frozen?0:v;f.sampled_at=now+=10000;
    if(velocity && lift.status.homed && !lift.status.stop_requested){
        mechanism_action_feedback_t physical;
        assert(amr_mechanism_action_physical_feedback(&lift,&f,&physical)==AMR_OK);
        assert(llabs(physical.velocity)<=10000);
        if(llabs(physical.velocity)>=9900){measured_ten=true;}
    }
    f.lower_active=f.zero_active=f.position<=0;f.upper_active=f.position>=top();
    f.stopped_confirmed=f.holding_verified=v==0;
    if(velocity){(void)amr_mechanism_velocity_step(&lift,&f,true,desired,generation,now);}
    else{(void)amr_mechanism_action_step(&lift,&f,true,now);}
}
static void lift_home(void)
{
    now=1000000;remainder=0;frozen=false;
    f=(mechanism_action_feedback_t){.boot_generation=1,.sampled_at=now,.position=3000,
        .position_valid=true,.zero_sensor_valid=true,.lower_valid=true,.upper_valid=true,
        .stopped_confirmed=true,.holding_verified=true};
    assert(amr_mechanism_action_init(&lift,MECHANISM_LIFT,&amr_lift_config.action,1,now)==AMR_OK);
    mechanism_action_request_t r={.op=MECHANISM_HOME,.action_id=1,.boot_generation=1,
        .speed_limit=1000,.accepted_at=now,.timeout_us=120000000};
    assert(amr_mechanism_action_submit(&lift,&r,&f,true,now)==AMR_OK);
    for(unsigned n=0;n<12500 && lift.status.result==MECHANISM_ACCEPTED;n++){lift_tick(false,0,0);}
    assert(lift.status.homed && lift.status.result==MECHANISM_SUCCEEDED);
}
static void lift_run(void)
{
    lift_home();bool reached_ten=false;measured_ten=false;
    for(unsigned n=0;n<1700;n++){
        lift_tick(true,10000,1);
        assert(lift.status.homed && lift.status.reason==MECHANISM_REASON_NONE);
        if(lift.status.velocity_intent==10000){reached_ten=true;}
    }
    assert(reached_ten && measured_ten && lift.reference.upper_valid && lift.status.position==72000);
    assert(lift.status.velocity_intent==0 && lift.status.stop_requested);
    assert(lift.velocity_blocked_direction==1);
    for(unsigned n=0;n<1700;n++){lift_tick(true,-10000,2);assert(lift.status.homed);}
    assert(lift.status.position==0 && lift.status.velocity_intent==0);
    /* Sub-millimetre commands retain nonzero intent; timeout/zero stops now,
     * while truthful stopped/holding evidence is still independently required. */
    for(unsigned n=0;n<100;n++){lift_tick(true,500,3);}
    assert(lift.status.velocity_intent==500);
    lift_tick(true,0,4);assert(lift.status.velocity_intent==0 && lift.status.phase==MECHANISM_STOPPING);
    for(unsigned n=0;n<70;n++){lift_tick(true,0,4);}
    assert(lift.status.homed && lift.status.phase==MECHANISM_IDLE);
    lift_home();for(unsigned n=0;n<350;n++){lift_tick(true,10000,1);}
    frozen=true;
    for(unsigned n=0;n<120 && lift.status.homed;n++){lift_tick(true,10000,1);}
    assert(!lift.status.homed && lift.status.reason==MECHANISM_REASON_NO_PROGRESS);
    assert(lift.status.velocity_intent==0);
    lift_home();for(unsigned k=0;k<350;k++){lift_tick(true,10000,1);}
    frozen=true;f.position-=1000;lift_tick(true,10000,1);
    assert(!lift.status.homed && lift.status.reason==MECHANISM_REASON_REVERSE);
    lift_home();for(unsigned k=0;k<350;k++){lift_tick(true,10000,1);}
    f.velocity=30000;f.sampled_at=now+=10000;
    (void)amr_mechanism_velocity_step(&lift,&f,true,10000,1,now);
    assert(!lift.status.homed && lift.status.reason==MECHANISM_REASON_OVERSPEED);
}
static bool sensor(int64_t x){x=amr_rotate_wrap(x);return x>=100000000 && x<=120000000;}
static void rotary_run(void)
{
    rotate_action_t c;uint32_t n=1000;
    mechanism_action_feedback_t g={.boot_generation=1,.sampled_at=n,.position=80000000,
        .position_valid=true,.zero_sensor_valid=true,.stopped_confirmed=true,.holding_verified=true};
    assert(amr_rotate_action_init(&c,&amr_rotate_config.action,1,n)==AMR_OK);
    mechanism_action_request_t r={.op=MECHANISM_HOME,.action_id=1,.boot_generation=1,
        .speed_limit=5000000,.accepted_at=n,.timeout_us=120000000};
    assert(amr_rotate_action_submit(&c,&r,&g,true,n)==AMR_OK);
    for(unsigned k=0;k<12000 && c.status.result==MECHANISM_ACCEPTED;k++){
        const int64_t v=c.status.velocity_intent;
        g.position+=v/100;g.velocity=v;g.sampled_at=n+=10000;g.zero_active=sensor(g.position);
        g.stopped_confirmed=g.holding_verified=v==0;amr_rotate_action_step(&c,&g,true,n);
    }
    assert(c.status.homed);const int64_t origin=c.origin;
    for(unsigned k=0;k<1500;k++){
        const int64_t v=c.status.velocity_intent;
        g.position+=v/100;g.velocity=v;g.sampled_at=n+=10000;g.zero_active=sensor(g.position);
        g.stopped_confirmed=g.holding_verified=v==0;
        amr_rotate_velocity_step(&c,&g,true,100000000,n);
        assert(c.status.homed && c.origin==origin && c.status.reason==MECHANISM_REASON_NONE);
    }
    assert(c.status.position>3*AMR_ROTATE_TURN); /* continuous multi-turn, no re-zero */
    n+=10000;g.sampled_at=n;amr_rotate_velocity_step(&c,&g,true,0,n);
    assert(c.status.velocity_intent==0 && c.status.phase==MECHANISM_STOPPING);
    for(unsigned k=0;k<70;k++){
        n+=10000;g.sampled_at=n;g.velocity=0;g.stopped_confirmed=g.holding_verified=true;
        amr_rotate_velocity_step(&c,&g,true,0,n);
    }
    assert(c.status.homed && c.status.phase==MECHANISM_IDLE && c.origin==origin);
    /* Eight virtual hours at the real 10ms kernel cadence, crossing multiple
     * uint32 microsecond wraps and the old cumulative angle bound. This is
     * numerical/state testing, never a claim of hardware endurance. */
    for(unsigned k=0;k<8u*3600u*100u;k++){
        const int64_t v=c.status.velocity_intent;
        g.position+=v/100;g.velocity=v;g.sampled_at=n+=10000;g.zero_active=sensor(g.position);
        g.stopped_confirmed=g.holding_verified=v==0;
        amr_rotate_velocity_step(&c,&g,true,100000000,n);
        assert(c.status.homed && c.origin==origin && c.status.reason==MECHANISM_REASON_NONE);
    }
    assert(c.status.position>INT64_C(2800000000000));
    n+=10000;g.sampled_at=n;amr_rotate_velocity_step(&c,&g,true,0,n);
    for(unsigned k=0;k<70;k++){
        n+=10000;g.sampled_at=n;g.velocity=0;g.stopped_confirmed=g.holding_verified=true;
        amr_rotate_velocity_step(&c,&g,true,0,n);
    }
    assert(c.status.homed && c.status.phase==MECHANISM_IDLE);
    for(unsigned k=0;k<400;k++){
        const int64_t v=c.status.velocity_intent;
        g.position+=v/100;g.velocity=v;g.sampled_at=n+=10000;g.zero_active=sensor(g.position);
        g.stopped_confirmed=g.holding_verified=v==0;
        amr_rotate_velocity_step(&c,&g,true,100000,n); /* 0.1 deg/s, below old HOME progress threshold */
        assert(c.status.homed && c.status.reason==MECHANISM_REASON_NONE);
    }
    const rotate_action_t good=c;const mechanism_action_feedback_t sample=g;const uint32_t time=n;
    g.position-=3000000;g.sampled_at=n+=10000;
    amr_rotate_velocity_step(&c,&g,true,100000,n);
    assert(!c.status.homed && c.status.reason==MECHANISM_REASON_REVERSE);
    for(unsigned k=0;k<70;k++){
        g.velocity=0;g.sampled_at=n+=10000;g.stopped_confirmed=g.holding_verified=true;
        amr_rotate_action_step(&c,&g,true,n);
    }
    assert(c.status.result==MECHANISM_FAILED && c.status.phase==MECHANISM_FAULT);
    c=good;g=sample;n=time;g.velocity=121000000;g.sampled_at=n+=10000;
    amr_rotate_velocity_step(&c,&g,true,100000,n);
    assert(!c.status.homed && c.status.reason==MECHANISM_REASON_OVERSPEED);
    c=good;g=sample;n=time;g.sampled_at=n+=10000;
    amr_rotate_velocity_step(&c,&g,false,100000000,n);
    assert(!c.status.homed && c.status.velocity_intent==0 && c.status.reason==MECHANISM_REASON_SAFETY);
}
int main(void){lift_run();rotary_run();puts("mechanism_velocity: physical HOME, full stroke, 10mm/s, limits, stop, stall, multi-turn PASS");return 0;}
