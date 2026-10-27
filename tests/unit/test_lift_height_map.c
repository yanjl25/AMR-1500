#include "lift_runtime.h"
#include "../../config/lift_height_commission_config.h"
#include <assert.h>
#include <limits.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
static void math_tests(void)
{
    const lift_height_map_t simple={.count=3,.negative_encoder_margin=500,
        .points={{0,0},{10000,20000},{20000,30000}}};
    int64_t x,y,v;
    assert(amr_lift_height_map_valid(&simple));
    assert(amr_lift_height_forward(&simple,5000,&y)==AMR_OK && y==10000);
    assert(amr_lift_height_forward(&simple,15000,&y)==AMR_OK && y==25000);
    assert(amr_lift_height_forward(&simple,-500,&y)==AMR_OK && y==-1000);
    assert(amr_lift_height_forward(&simple,-501,&y)==AMR_ERR_RANGE);
    assert(amr_lift_height_forward(&simple,20001,&y)==AMR_ERR_RANGE);
    assert(amr_lift_height_inverse(&simple,30001,&x)==AMR_ERR_RANGE);
    assert(amr_lift_height_inverse(&simple,INT64_MIN,&x)==AMR_ERR_RANGE);
    assert(amr_lift_height_safe_output(&simple,INT64_MIN,&v)==AMR_ERR_RANGE);
    assert(amr_lift_height_velocity(&simple,10000,-100,&v)==AMR_OK && v==-200);
    assert(amr_lift_height_velocity(&simple,15000,100,&v)==AMR_OK && v==100);
    assert(amr_lift_height_safe_output(&simple,1000,&v)==AMR_OK && v==500);
    lift_height_map_t bad=simple;bad.count=1;assert(!amr_lift_height_map_valid(&bad));
    bad=simple;bad.points[1].encoder_um=0;assert(!amr_lift_height_map_valid(&bad));
    bad=simple;bad.points[2].height_um=20000;assert(!amr_lift_height_map_valid(&bad));
    bad=simple;bad.points[2].encoder_um=INT64_MAX;assert(!amr_lift_height_map_valid(&bad));
    assert(amr_lift_height_forward(NULL,0,&y)==AMR_ERR_PARAM);
    const lift_height_map_t *m=&amr_lift_measured_height;
    const int64_t anchors[]={0,24000,45000,61000,69000};
    for(unsigned i=0;i<5;i++){
        assert(amr_lift_height_forward(m,m->points[i].encoder_um,&y)==AMR_OK && y==anchors[i]);
    }
    for(int64_t h=0;h<=69000;h+=137){
        assert(amr_lift_height_inverse(m,h,&x)==AMR_OK);
        assert(amr_lift_height_forward(m,x,&y)==AMR_OK && llabs(y-h)<=2);
        for(int sign=-1;sign<=1;sign+=2){
            assert(amr_lift_height_safe_output(m,sign*1000,&v)==AMR_OK);
            assert(amr_lift_height_velocity(m,x,v,&y)==AMR_OK && llabs(y)<=1000);
        }
    }
}
static amr_motor_status_t motor;
static state_safety_t safety;
static lift_runtime_status_t status;
static uint32_t now=1000000,id;
static int64_t remainder;
static bool lower;
static bool allowed=true;
static int64_t peak_feedback_speed;
static void tick(void)
{
    const int64_t n=(int64_t)motor.velocity*65536*10000+remainder;
    const int64_t d=INT64_C(60)*17942*1000000;
    motor.position_inc+=(int32_t)(n/d);remainder=n%d;
    if(motor.position_inc>=0){lower=true;}
    if(motor.position_inc < -4275){lower=false;}
    safety.di_bits=lower?2:0;safety.stamp=now+=10000;
    motor.last_fb=motor.last_sw=motor.last_alive=motor.last_target_cmd=now;
    amr_lift_runtime_step(&motor,&safety,allowed,true,!lower,NULL,now,&status);
    motor.target_cmd=motor.velocity=status.drive_target;
    amr_lift_runtime_report_output(status.drive_target,AMR_OK);
    assert(llabs(status.feedback.velocity)<=amr_lift_config.action.max_speed);
    if(llabs(status.feedback.velocity)>peak_feedback_speed){peak_feedback_speed=llabs(status.feedback.velocity);}
}
static mechanism_action_request_t request(mechanism_op_t op,int64_t target)
{
    return (mechanism_action_request_t){.op=op,.action_id=++id,.boot_generation=1,
        .target=target,.speed_limit=amr_lift_config.action.max_speed,.accepted_at=now,.timeout_us=120000000};
}
static void complete(mechanism_result_t expected)
{
    for(unsigned i=0;i<12100 && status.action.result==MECHANISM_ACCEPTED;i++){tick();}
    if(status.action.result!=expected){fprintf(stderr,"result=%d reason=%d phase=%d position=%ld raw=%ld\n",
        status.action.result,status.action.reason,status.action.phase,(long)status.action.position,(long)motor.position_inc);}
    assert(status.action.result==expected && status.drive_target==0);
    assert(status.feedback.stopped_confirmed && status.feedback.holding_verified);
}
static void submit(mechanism_op_t op,int64_t target)
{
    mechanism_action_request_t r=request(op,target);
    assert(amr_lift_runtime_enqueue(&r)==AMR_OK);tick();complete(MECHANISM_SUCCEEDED);
}
static void move(int64_t target)
{
    submit(MECHANISM_POSITION,target);
    assert(status.action.homed && status.height_feedback_mapped);
    /* Deliberately far stricter than the external +/-10mm acceptance. */
    assert(llabs(status.action.position-target)<=250);
    state_mechanism_t public_state;memset(&public_state,0,sizeof(public_state));
    amr_lift_runtime_merge_state(&status,&public_state);
    assert(public_state.lift.position_valid && llabs(public_state.lift.position-target/1000)<=1);
}
int main(void)
{
    math_tests();
    motor.online=motor.sw_seen=motor.fb_seen=motor.target_cmd_seen=true;
    motor.state=AMR_MOTOR_ST_READY;motor.mode_actual=3;motor.status_word=0x5637;
    motor.position_inc=-500000;safety.sampled=safety.io_valid=true;
    assert(amr_lift_runtime_init(&amr_lift_config,1,now)==AMR_OK);
    amr_lift_runtime_set_online(true);for(unsigned i=0;i<80;i++){tick();}
    assert(!status.action.position_valid && !status.height_feedback_mapped);
    submit(MECHANISM_HOME,0);
    const int32_t raw_zero=motor.position_inc;
    move(10000);move(60000);move(10000);
#if defined(AMR_LIFT_HEIGHT_SPEED10_BENCH) && AMR_LIFT_HEIGHT_SPEED10_BENCH
    assert(peak_feedback_speed>8000 && peak_feedback_speed<=10000);
#endif
    move(35000);
    /* Independently interpolated count from measured 24/45mm points, not
     * old nominal 35mm (~436k). This catches a display-only correction. */
    assert(llabs((int64_t)raw_zero-motor.position_inc-345523)<4000);
    move(65000);
    assert(llabs((int64_t)raw_zero-motor.position_inc-710574)<6000);
    move(35000);submit(MECHANISM_HOME,0);move(2000);
    mechanism_action_request_t r=request(MECHANISM_POSITION,35000);
    const uint32_t moving_id=r.action_id;
    assert(amr_lift_runtime_enqueue(&r)==AMR_OK);
    for(unsigned i=0;i<200;i++){tick();}
    r=request(MECHANISM_CANCEL,0);r.cancel_action_id=moving_id;
    assert(amr_lift_runtime_enqueue(&r)==AMR_OK);tick();complete(MECHANISM_CANCELED);
    /* Out-of-map feedback must invalidate height and force zero. */
    motor.position_inc=-900000;tick();
    assert(!status.action.homed && !status.action.position_valid && status.drive_target==0);
    /* Safety latches are not cleared at runtime: simulate a fresh MCU boot
     * for the independent safety/session case. */
    motor.velocity=motor.target_cmd=0;remainder=0;motor.position_inc=-10000;
    assert(amr_lift_runtime_init(&amr_lift_config,1,now)==AMR_OK);
    amr_lift_runtime_set_online(true);for(unsigned i=0;i<80;i++){tick();}
    submit(MECHANISM_HOME,0);move(2000);
    allowed=false;tick();
    assert(status.drive_target==0 && !status.action.homed && !status.action.position_valid);
    allowed=true;amr_lift_runtime_set_online(false);tick();
    amr_lift_runtime_set_online(true);for(unsigned i=0;i<80;i++){tick();}
    assert(status.drive_target==0 && !status.action.homed);
    lift_runtime_config_t bad=amr_lift_config;bad.action.maximum=72000;
    assert(amr_lift_runtime_init(&bad,2,now)==AMR_ERR_PARAM);
    puts("height map: bounds, interpolation, speed, HOME/35/65/return, re-HOME, cancel, safety, session and out-of-map stop passed (ideal plant)");
    return 0;
}
