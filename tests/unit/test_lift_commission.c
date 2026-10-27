#include "lift_runtime.h"
#include "../../config/lift_commission_config.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
static amr_motor_status_t motor;
static state_safety_t safety;
static lift_runtime_status_t status;
static uint32_t now=1000000;
static int64_t remainder;
static bool lower=true;
static void tick(void)
{
    const int64_t numerator=(int64_t)motor.velocity*65536*10000+remainder;
    const int64_t divisor=INT64_C(60)*17942*1000000;
    motor.position_inc+=(int32_t)(numerator/divisor);remainder=numerator%divisor;
    if(motor.position_inc>=894000){lower=true;}
    if(motor.position_inc<889725){lower=false;}
    safety.di_bits=lower?2:0;safety.stamp=now+=10000;
    motor.last_fb=motor.last_sw=motor.last_alive=motor.last_target_cmd=now;
    amr_lift_runtime_step(&motor,&safety,true,true,!lower,NULL,now,&status);
    motor.target_cmd=motor.velocity=status.drive_target;
    amr_lift_runtime_report_output(status.drive_target,AMR_OK);
}
static mechanism_action_request_t request(mechanism_op_t op,uint32_t id,int64_t height)
{return (mechanism_action_request_t){.op=op,.action_id=id,.boot_generation=1,
    .target=height,.speed_limit=500,.accepted_at=now,.timeout_us=30000000};}
static void complete(void)
{
    for(unsigned i=0;i<3000 && status.action.result==MECHANISM_ACCEPTED;i++){tick();}
    assert(status.action.result==MECHANISM_SUCCEEDED && status.feedback.holding_verified &&
        status.feedback.stopped_confirmed && status.drive_target==0);
}
int main(void)
{
    memset(&motor,0,sizeof(motor));motor.online=motor.sw_seen=motor.fb_seen=motor.target_cmd_seen=true;
    motor.state=AMR_MOTOR_ST_READY;motor.mode_actual=3;motor.status_word=0x5637;
    motor.position_inc=894090;safety.sampled=safety.io_valid=true;
    assert(amr_lift_runtime_init(&amr_lift_config,1,now)==AMR_OK);
    amr_lift_runtime_set_online(true);for(unsigned i=0;i<80;i++){tick();}
    assert(status.feedback.holding_verified && status.motion_configured);
    mechanism_action_request_t r=request(MECHANISM_HOME,1,0);
    assert(amr_lift_runtime_enqueue(&r)==AMR_OK);tick();
    assert(status.action.phase==MECHANISM_HOME_CLEAR && status.drive_target<0);
    complete();assert(status.action.homed && status.action.position_valid);
    r=request(MECHANISM_POSITION,2,6000);
    assert(amr_lift_runtime_enqueue(&r)==AMR_ERR_RANGE);
    r=request(MECHANISM_POSITION,2,2000);r.speed_limit=501;
    assert(amr_lift_runtime_enqueue(&r)==AMR_ERR_RANGE);
    r.speed_limit=500;assert(amr_lift_runtime_enqueue(&r)==AMR_OK);tick();complete();
    assert(status.action.position>=1500 && status.action.position<=2500);
    r=request(MECHANISM_POSITION,3,5000);assert(amr_lift_runtime_enqueue(&r)==AMR_OK);
    for(unsigned i=0;i<60;i++){tick();}
    r=request(MECHANISM_CANCEL,4,0);r.cancel_action_id=3;
    assert(amr_lift_runtime_enqueue(&r)==AMR_OK);tick();assert(status.drive_target==0);
    for(unsigned i=0;i<200 && status.action.result==MECHANISM_ACCEPTED;i++){tick();}
    assert(status.action.result==MECHANISM_CANCELED && status.feedback.holding_verified);
    puts("lift_commission: raw encoder/hysteresis HOME, bounded POSITION and verified CANCEL passed");
    return 0;
}
