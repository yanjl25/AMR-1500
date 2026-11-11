#include "lift_powered_hold.h"
#include <assert.h>
#include <limits.h>
#include <stdio.h>
#include <string.h>
static lift_powered_hold_t ctx;
static lift_powered_hold_status_t state;
static amr_motor_status_t motor;
static uint32_t now, stop_at;
static const lift_powered_hold_config_t cfg={100000,1500000,30000,2};
static void sample(void)
{motor.last_fb=motor.last_target_cmd=motor.last_sw=motor.last_alive=now;}
static void step(void)
{amr_lift_powered_hold_step(&ctx,&motor,7,stop_at,now,&state);}
static void tick(void){now+=10000;sample();step();}
static void reset(void)
{
    assert(amr_lift_powered_hold_init(&ctx,&cfg)==AMR_OK);
    memset(&motor,0,sizeof(motor));now=1000000;stop_at=now-1;
    motor.online=motor.sw_seen=motor.fb_seen=motor.target_cmd_seen=true;
    motor.state=AMR_MOTOR_ST_READY;motor.mode_actual=3;motor.status_word=0x5637;
    motor.position_inc=INT32_MIN+10;sample();step();
}
static void mature(void){for(unsigned i=0;i<4;i++){tick();}assert(state.observed);}
int main(void)
{
    reset();assert(state.inputs_valid && !state.observed);mature();
    reset();for(unsigned i=0;i<4;i++){now+=10000;step();}assert(!state.observed);
    motor.last_fb=now-100000;step();assert(!state.inputs_valid && !state.observed);
    reset();mature();motor.velocity=1;tick();assert(!state.observed);
    motor.velocity=0;tick();assert(!state.observed);mature();
    motor.target_cmd=1;tick();assert(!state.observed);
    reset();mature();motor.position_inc+=2;tick();assert(state.observed);
    motor.position_inc++;tick();assert(!state.observed);mature();
    motor.position_inc=INT32_MAX;tick();assert(!state.observed); /* 64-bit span. */
    reset();mature();now+=100000;sample();step();assert(!state.observed);mature();
    stop_at=now;step();assert(!state.inputs_valid);tick();assert(!state.observed);mature();
    amr_lift_powered_hold_step(&ctx,&motor,8,stop_at,now,&state);assert(!state.observed);
    reset();mature();motor.status_word=0x4231;tick();assert(!state.observed);
    reset();mature();motor.faults=1;tick();assert(!state.observed);
    reset();mature();motor.last_fb=now+1;step();assert(!state.observed);
    reset();mature();motor.last_target_cmd=stop_at;step();assert(!state.observed);
    reset();now=UINT32_MAX-20000;stop_at=now-1;sample();step();mature();
    assert(state.observed); /* Valid timer wrap. */
    reset();mature();
    /* 145 simulated minutes: crosses the signed half-range and two full
     * microsecond timer wraps without sleeping or fabricating stale input. */
    for(unsigned i=0;i<870000u;i++){tick();assert(state.inputs_valid && state.observed);}
    now+=100000;sample();step();assert(!state.observed);mature();
    stop_at=now;step();assert(!state.inputs_valid);mature();
    reset();stop_at=now+200000;step();
    for(unsigned i=0;i<20u;i++){tick();assert(!state.observed);}
    mature(); /* A future stop edge must not mature before it occurs. */
    lift_powered_hold_config_t bad=cfg;bad.settle_us=0;
    assert(amr_lift_powered_hold_init(&ctx,&bad)==AMR_ERR_PARAM);tick();assert(!state.observed);
    reset();
    motor.velocity=-10;
    for(unsigned i=0;i<5;i++){
        now+=10000;sample();
        amr_lift_powered_hold_step_with_speed_limit(&ctx,&motor,7,stop_at,now,10,&state);
    }
    assert(state.observed);
    motor.position_inc+=3;
    now+=10000;sample();
    amr_lift_powered_hold_step_with_speed_limit(&ctx,&motor,7,stop_at,now,10,&state);
    assert(!state.observed); /* In-band speed cannot conceal position drift. */
    motor.velocity=-11;
    now+=10000;sample();
    amr_lift_powered_hold_step_with_speed_limit(&ctx,&motor,7,stop_at,now,10,&state);
    assert(!state.inputs_valid && !state.observed);
    puts("lift_powered_hold: freshness, drift, exact zero, causal order, gap and wrap passed");
    return 0;
}
