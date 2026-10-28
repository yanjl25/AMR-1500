#include "mechanism_action.h"
#include "../../config/lift_height_commission_config.h"
#include <assert.h>
#include <limits.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
static mechanism_action_t context;
static mechanism_action_feedback_t feedback;
static uint32_t now,id;
static int64_t lower,upper,remainder;
static bool missing_lower,missing_upper,freeze,wrong_velocity,holding,allowed;
static int64_t nominal_span(void)
{return amr_lift_measured_height.points[amr_lift_measured_height.count-1].encoder_um;}
static void reset(void)
{
    now=1000000;id=0;remainder=0;lower=1000;upper=lower+nominal_span()+2000;
    missing_lower=missing_upper=freeze=wrong_velocity=false;holding=allowed=true;
    memset(&feedback,0,sizeof(feedback));feedback.boot_generation=9;
    feedback.position=lower+10000;
    feedback.position_valid=feedback.zero_sensor_valid=feedback.lower_valid=feedback.upper_valid=true;
    feedback.sampled_at=now;feedback.stopped_confirmed=feedback.holding_verified=true;
    assert(amr_mechanism_action_init(&context,MECHANISM_LIFT,&amr_lift_config.action,9,now)==AMR_OK);
}
static void tick(void)
{
    int64_t velocity;
    assert(amr_mechanism_action_encoder_velocity(&context,&velocity)==AMR_OK);
    if(!freeze){
        const int64_t delta=velocity*10000+remainder;
        feedback.position+=delta/1000000;remainder=delta%1000000;
    }
    feedback.velocity=freeze?(wrong_velocity?2000:0):velocity;
    if(missing_lower){feedback.lower_active=false;}
    else if(feedback.position<=lower){feedback.lower_active=true;}
    else if(feedback.position>lower+200){feedback.lower_active=false;}
    feedback.zero_active=feedback.lower_active;
    if(missing_upper){feedback.upper_active=false;}
    else if(feedback.position>=upper){feedback.upper_active=true;}
    else if(feedback.position<upper-200){feedback.upper_active=false;}
    feedback.stopped_confirmed=velocity==0;
    feedback.holding_verified=holding && feedback.stopped_confirmed;
    feedback.sampled_at=now+=10000;
    (void)amr_mechanism_action_step(&context,&feedback,allowed,now);
}
static void submit(mechanism_op_t op,int64_t target)
{
    mechanism_action_request_t r={.op=op,.action_id=++id,.boot_generation=9,
        .target=target,.speed_limit=10000,.accepted_at=now,.timeout_us=120000000,
        .cancel_action_id=context.status.action_id};
    assert(amr_mechanism_action_submit(&context,&r,&feedback,allowed,now)==AMR_OK);
}
static void complete(mechanism_result_t expected)
{
    for(unsigned i=0;i<12500 && context.status.result==MECHANISM_ACCEPTED;i++){tick();}
    if(context.status.result!=expected){fprintf(stderr,"result=%d reason=%d phase=%d height=%ld encoder=%ld ",
        context.status.result,context.status.reason,context.status.phase,
        (long)context.status.position,(long)feedback.position);
        fprintf(stderr,"op=%d id=%lu target=%ld\n",context.request.op,(unsigned long)id,(long)context.request.target);}
    assert(context.status.result==expected && context.status.velocity_intent==0 && context.status.stop_requested);
}
static void home(void)
{
    submit(MECHANISM_HOME,0);complete(MECHANISM_SUCCEEDED);
    assert(context.status.homed && context.status.position_valid && context.status.position==0);
    assert(context.reference.lower_valid && !context.reference.upper_valid);
}
static void position(int64_t target)
{submit(MECHANISM_POSITION,target);complete(MECHANISM_SUCCEEDED);}
static void wait_limit_stop(void)
{
    for(unsigned i=0;i<12000 && !context.calibrate_limit && context.status.result==MECHANISM_ACCEPTED;i++){tick();}
    assert(context.calibrate_limit && context.status.phase==MECHANISM_STOPPING && context.status.velocity_intent==0);
}
static void projection(void)
{
    const lift_height_map_t shape={.count=3,.negative_encoder_margin=500,
        .points={{0,0},{30000,45000},{72000,72000}}};
    lift_endpoint_reference_t r={0};int64_t h,v,out;
    assert(amr_lift_reference_anchor(&shape,&r,true,75000,10000)==AMR_ERR_NOT_READY);
    assert(amr_lift_reference_anchor(&shape,&r,false,1000,10000)==AMR_OK);
    assert(amr_lift_reference_project(&shape,&r,31000,0,10000,&h,&v)==AMR_OK && h==45000 && v==0);
    assert(amr_lift_reference_anchor(&shape,&r,true,75000,10000)==AMR_OK);
    assert(r.span_encoder==74000 && r.upper_valid && r.updates==2);
    assert(amr_lift_reference_project(&shape,&r,75000,0,10000,&h,&v)==AMR_OK && h==72000 && v==0);
    assert(amr_lift_reference_project(&shape,&r,31833,1000,10000,&h,&v)==AMR_OK && llabs(h-45000)<5 && v>0);
    assert(amr_lift_reference_output(&shape,&r,10000,&out)==AMR_OK);
    assert(amr_lift_reference_project(&shape,&r,10000,out,10000,&h,&v)==AMR_OK && v<=10000);
    const lift_endpoint_reference_t saved=r;
    assert(amr_lift_reference_anchor(&shape,&r,true,31000,10000)==AMR_ERR_RANGE);
    assert(memcmp(&r,&saved,sizeof(r))==0); /* rejected anchors are transactional */
    assert(amr_lift_reference_anchor(&shape,&r,false,800,10000)==AMR_OK);
    assert(amr_lift_reference_project(&shape,&r,800,0,10000,&h,&v)==AMR_OK && h==0 && v==0);
    assert(amr_lift_reference_project(&shape,&r,INT64_MAX,0,10000,&h,&v)==AMR_ERR_RANGE);
    assert(amr_lift_reference_project(&shape,&r,800,INT64_MIN,10000,&h,&v)==AMR_ERR_RANGE);
    amr_lift_reference_reset(&r);assert(!r.lower_valid && !r.upper_valid && r.updates==0);
    assert(amr_lift_reference_anchor(&shape,&r,false,0,10000)==AMR_OK);
    assert(amr_lift_reference_project(&shape,&r,-6666,0,10000,&h,&v)==AMR_OK);
    assert(amr_lift_reference_project(&shape,&r,-6668,0,10000,&h,&v)==AMR_ERR_RANGE);
    assert(amr_lift_reference_project(&shape,&r,87555,0,10000,&h,&v)==AMR_OK);
    assert(amr_lift_reference_project(&shape,&r,87558,0,10000,&h,&v)==AMR_ERR_RANGE);
    assert(amr_lift_reference_anchor(&shape,&r,true,100000,10000)==AMR_ERR_RANGE);
}
static void roundtrips(void)
{
    reset();home();
    for(unsigned i=0;i<3;i++){
        position(72000);
        assert(context.reference.upper_valid && context.status.position==72000);
        assert(context.reference.span_encoder==context.reference.upper_encoder-context.reference.lower_encoder);
        /* Sensor edge repeat variation must correct the next trip's reference. */
        lower-=40;position(0);
        assert(context.status.position==0 && context.reference.lower_encoder==feedback.position);
    }
    position(35000);assert(llabs(context.status.position-35000)<=250);
    position(0);const uint32_t updates=context.reference.updates;
    position(0);assert(context.reference.updates==updates+1 && context.status.position==0);
    position(72000);home();assert(!context.reference.upper_valid);
}
static void stop_and_hold(void)
{
    reset();home();submit(MECHANISM_POSITION,72000);wait_limit_stop();
    holding=false;for(unsigned i=0;i<50;i++){tick();}
    assert(context.status.result==MECHANISM_ACCEPTED && !context.reference.upper_valid);
    holding=true;complete(MECHANISM_SUCCEEDED);assert(context.status.position==72000);
    reset();home();submit(MECHANISM_POSITION,72000);wait_limit_stop();
    submit(MECHANISM_CANCEL,0);complete(MECHANISM_CANCELED);
    assert(!context.reference.upper_valid && !context.calibrate_limit);
    reset();home();submit(MECHANISM_POSITION,72000);wait_limit_stop();
    missing_upper=true;complete(MECHANISM_FAILED);
    assert(context.status.reason==MECHANISM_REASON_LIMIT && !context.status.homed);
}
static void ordinary_position_reaching_limit(void)
{
    reset();int64_t raw_span;
    assert(amr_lift_height_inverse(&amr_lift_measured_height,63000,&raw_span)==AMR_OK);
    upper=lower+raw_span;home();position(65000);
    /* Near-end target meets the physical upper switch before its estimated
     * target. It stops normally, calibrates 72mm and uses the agreed 10mm
     * final target tolerance, rather than latching a LIMIT fault. */
    assert(context.status.position==72000 && context.status.reason==MECHANISM_REASON_NONE);
    reset();home();position(72000);lower+=8000;position(7000);
    assert(context.status.position==0 && context.status.reason==MECHANISM_REASON_NONE);
    reset();now=UINT32_MAX-100000u;context.last_step=now;feedback.sampled_at=now;
    home();position(72000);assert(context.status.position==72000);
}
static void overtravel(void)
{
    reset();home();missing_upper=true;submit(MECHANISM_POSITION,72000);complete(MECHANISM_FAILED);
    assert(context.status.reason==MECHANISM_REASON_RANGE && !context.status.homed);
    reset();home();position(72000);missing_lower=true;
    submit(MECHANISM_POSITION,0);complete(MECHANISM_FAILED);
    assert(context.status.reason==MECHANISM_REASON_RANGE && !context.reference.lower_valid);
}
static void stall(void)
{
    for(unsigned fake=0;fake<2;fake++){
        reset();home();position(35000);submit(MECHANISM_POSITION,72000);
        for(unsigned i=0;i<100;i++){tick();}
        const uint32_t began=now;freeze=true;wrong_velocity=fake!=0;
        for(unsigned i=0;i<120 && context.status.reason==MECHANISM_REASON_NONE;i++){tick();}
        assert(context.status.reason==MECHANISM_REASON_NO_PROGRESS && context.status.velocity_intent==0);
        assert(amr_time_diff(now,began)<=1100000u && !context.status.homed);
    }
}
static void faults_and_freshness(void)
{
    reset();home();position(35000);submit(MECHANISM_POSITION,72000);tick();
    feedback.lower_active=feedback.upper_active=true;feedback.sampled_at=now+=10000;
    (void)amr_mechanism_action_step(&context,&feedback,true,now);
    assert(context.status.reason==MECHANISM_REASON_LIMIT && !context.reference.lower_valid);
    reset();home();position(35000);submit(MECHANISM_POSITION,72000);tick();
    feedback.upper_active=true;feedback.sampled_at=now+=10000;
    (void)amr_mechanism_action_step(&context,&feedback,true,now);
    assert(context.status.reason==MECHANISM_REASON_LIMIT && context.status.velocity_intent==0);
    reset();home();submit(MECHANISM_POSITION,72000);tick();
    feedback.position=upper;feedback.upper_active=true;feedback.sampled_at=now+=10000;
    (void)amr_mechanism_action_step(&context,&feedback,false,now);
    assert(context.status.reason==MECHANISM_REASON_SAFETY && !context.reference.upper_valid);
    reset();home();submit(MECHANISM_POSITION,72000);tick();
    feedback.upper_active=true;feedback.sampled_at=now-100000u;
    (void)amr_mechanism_action_step(&context,&feedback,true,now);
    assert(context.status.reason==MECHANISM_REASON_FEEDBACK && !context.reference.upper_valid);
    reset();home();submit(MECHANISM_POSITION,72000);tick();
    feedback.position=upper;feedback.upper_active=true;feedback.velocity=100000;
    feedback.lower_active=feedback.zero_active=false;
    feedback.sampled_at=now+=10000;
    (void)amr_mechanism_action_step(&context,&feedback,true,now);
    assert(context.status.reason==MECHANISM_REASON_OVERSPEED && !context.reference.upper_valid);
    reset();home();position(35000);submit(MECHANISM_POSITION,72000);tick();
    feedback.position=upper;feedback.upper_active=true;
    now=context.request.accepted_at+context.request.timeout_us;feedback.sampled_at=now;
    (void)amr_mechanism_action_step(&context,&feedback,true,now);
    assert(context.status.result!=MECHANISM_SUCCEEDED && !context.reference.upper_valid);
}
static amr_motor_status_t motor;
static state_safety_t safety;
static lift_runtime_status_t runtime;
static bool motor_frozen;
static int64_t motor_remainder;
static bool motor_lower,motor_upper;
static void motor_tick(void)
{
    if(!motor_frozen){
        const int64_t n=(int64_t)motor.velocity*65536*10000+motor_remainder;
        const int64_t d=INT64_C(60)*17942*1000000;
        motor.position_inc+=(int32_t)(n/d);motor_remainder=n%d;
    }
    if(motor.position_inc>=0){motor_lower=true;}
    else if(motor.position_inc < -4275){motor_lower=false;}
    if(motor.position_inc<=-907364){motor_upper=true;}
    else if(motor.position_inc > -903089){motor_upper=false;}
    now+=10000;safety.stamp=now;safety.di_bits=(motor_lower?2u:0u)|(motor_upper?1u:0u);
    motor.last_fb=motor.last_sw=motor.last_alive=motor.last_target_cmd=now;
    amr_lift_runtime_step(&motor,&safety,true,!motor_upper,!motor_lower,NULL,now,&runtime);
    motor.target_cmd=runtime.drive_target;motor.velocity=motor_frozen?0:runtime.drive_target;
    amr_lift_runtime_report_output(runtime.drive_target,AMR_OK);
}
static void motor_start(void)
{
    memset(&motor,0,sizeof(motor));memset(&safety,0,sizeof(safety));
    motor.online=motor.sw_seen=motor.fb_seen=motor.target_cmd_seen=true;
    motor.state=AMR_MOTOR_ST_READY;motor.mode_actual=3;motor.status_word=0x5637;
    motor.position_inc=-10000;safety.sampled=safety.io_valid=true;
    motor_frozen=motor_lower=motor_upper=false;motor_remainder=0;id=0;
    assert(amr_lift_runtime_init(&amr_lift_config,9,now)==AMR_OK);
    amr_lift_runtime_set_online(true);for(unsigned i=0;i<80;i++){motor_tick();}
}
static void motor_goal(mechanism_op_t op,int64_t target)
{
    const mechanism_action_request_t r={.op=op,.action_id=++id,.boot_generation=9,
        .target=target,.speed_limit=10000,.accepted_at=now,.timeout_us=120000000};
    assert(amr_lift_runtime_enqueue(&r)==AMR_OK);motor_tick();
}
static void motor_complete(void)
{
    for(unsigned i=0;i<12500 && runtime.action.result==MECHANISM_ACCEPTED;i++){motor_tick();}
    if(runtime.action.result!=MECHANISM_SUCCEEDED){fprintf(stderr,"runtime result=%d reason=%d phase=%d\n",
        runtime.action.result,runtime.action.reason,runtime.action.phase);}
    assert(runtime.action.result==MECHANISM_SUCCEEDED && runtime.drive_target==0);
    assert(runtime.feedback.stopped_confirmed && runtime.feedback.holding_verified);
}
static void runtime_integration(void)
{
    motor_start();motor_goal(MECHANISM_HOME,0);motor_complete();
    assert(runtime.limit_reference_enabled && runtime.limit_reference.lower_valid && runtime.action.position==0);
    motor_goal(MECHANISM_POSITION,72000);motor_complete();
    assert(runtime.action.position==72000 && runtime.limit_reference.upper_valid);
    state_mechanism_t state={0};amr_lift_runtime_merge_state(&runtime,&state);
    assert(state.lift.position_valid && state.lift.position==72);
    motor_goal(MECHANISM_POSITION,0);motor_complete();
    assert(runtime.action.position==0 && runtime.limit_reference.lower_encoder==
        -(int64_t)motor.position_inc*5288/65536);
    motor_goal(MECHANISM_POSITION,35000);motor_complete();
    motor_goal(MECHANISM_POSITION,72000);for(unsigned i=0;i<100;i++){motor_tick();}
    motor_frozen=true;for(unsigned i=0;i<120;i++){motor_tick();}
    assert(runtime.drive_target==0 && runtime.action.reason==MECHANISM_REASON_NO_PROGRESS);
    for(unsigned i=0;i<100;i++){motor_tick();}
    amr_lift_runtime_merge_state(&runtime,&state);
    assert(state.lift.state==4 && state.lift.fault_code==0x800cu && !state.lift.position_valid);
    motor_start();motor_goal(MECHANISM_HOME,0);motor_complete();
    motor_goal(MECHANISM_POSITION,72000);for(unsigned i=0;i<100;i++){motor_tick();}
    amr_lift_runtime_set_online(false);motor_tick();
    assert(runtime.drive_target==0 && runtime.action.homed && runtime.limit_reference.lower_valid);
    amr_lift_runtime_set_online(true);for(unsigned i=0;i<100;i++){motor_tick();}
    assert(runtime.drive_target==0 && runtime.action.homed && runtime.limit_reference.lower_valid);
}
int main(void)
{
    projection();roundtrips();stop_and_hold();ordinary_position_reaching_limit();overtravel();stall();faults_and_freshness();
    runtime_integration();
    mechanism_action_config_t bad=amr_lift_config.action;bad.overtravel_margin=0;
    assert(amr_mechanism_action_init(&context,MECHANISM_LIFT,&bad,9,now)==AMR_ERR_PARAM);
    puts("lift endpoints: nonlinear references, 0/72 limits, repeated trips, 10mm guards, raw encoder stall, cancel, hold, safety and stale inputs passed (simulated plant)");
    return 0;
}
