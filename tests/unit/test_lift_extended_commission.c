#include "lift_runtime.h"
#include "../../config/lift_extended_commission_config.h"
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
static amr_motor_status_t motor;
static state_safety_t safety;
static lift_runtime_status_t status;
static uint32_t now=1000000,id;
static int64_t remainder;
static bool lower;
static void tick(void)
{
    const int64_t n=(int64_t)motor.velocity*65536*10000+remainder;
    const int64_t d=INT64_C(60)*17942*1000000;
    motor.position_inc+=(int32_t)(n/d);remainder=n%d;
    if(motor.position_inc>=894000){lower=true;}
    if(motor.position_inc<889725){lower=false;}
    safety.di_bits=lower?2:0;safety.stamp=now+=10000;
    motor.last_fb=motor.last_sw=motor.last_alive=motor.last_target_cmd=now;
    amr_lift_runtime_step(&motor,&safety,true,true,!lower,NULL,now,&status);
    motor.target_cmd=motor.velocity=status.drive_target;
    amr_lift_runtime_report_output(status.drive_target,AMR_OK);
}
static mechanism_action_request_t request(mechanism_op_t op,int64_t target,int64_t speed)
{
    return (mechanism_action_request_t){.op=op,.action_id=++id,.boot_generation=1,
        .target=target,.speed_limit=speed,.accepted_at=now,.timeout_us=90000000};
}
static void complete(void)
{
    for(unsigned i=0;i<9000 && status.action.result==MECHANISM_ACCEPTED;i++){tick();}
    assert(status.action.result==MECHANISM_SUCCEEDED && status.drive_target==0);
    assert(status.feedback.stopped_confirmed && status.feedback.holding_verified);
}
static void move(int64_t target,int64_t speed)
{
    mechanism_action_request_t r=request(MECHANISM_POSITION,target,speed);
    assert(amr_lift_runtime_enqueue(&r)==AMR_OK);tick();complete();
    assert(llabs(status.action.position-target)<=5000);
}
int main(void)
{
    memset(&motor,0,sizeof(motor));
    motor.online=motor.sw_seen=motor.fb_seen=motor.target_cmd_seen=true;
    motor.state=AMR_MOTOR_ST_READY;motor.mode_actual=3;motor.status_word=0x5637;
    motor.position_inc=870000;safety.sampled=safety.io_valid=true;
    assert(amr_lift_runtime_init(&amr_lift_config,1,now)==AMR_OK);
    amr_lift_runtime_set_online(true);for(unsigned i=0;i<80;i++){tick();}
    mechanism_action_request_t r=request(MECHANISM_HOME,0,2000);
    assert(amr_lift_runtime_enqueue(&r)==AMR_OK);tick();complete();
    assert(status.action.homed && status.action.position_valid);
    const int64_t path[]={10000,35000,65000,10000};
    for(unsigned i=0;i<4;i++){move(path[i],2000);}
    move(60000,5000);move(10000,5000);move(60000,10000);move(10000,10000);
    r=request(MECHANISM_POSITION,65001,2000);
    assert(amr_lift_runtime_enqueue(&r)==AMR_ERR_RANGE);
    r=request(MECHANISM_POSITION,30000,10001);
    assert(amr_lift_runtime_enqueue(&r)==AMR_ERR_RANGE);
    move(35000,2000);r=request(MECHANISM_HOME,0,2000);
    assert(amr_lift_runtime_enqueue(&r)==AMR_OK);tick();complete();
    r=request(MECHANISM_POSITION,60000,10000);
    const uint32_t canceled=r.action_id;
    assert(amr_lift_runtime_enqueue(&r)==AMR_OK);
    for(unsigned i=0;i<200;i++){tick();}
    r=request(MECHANISM_CANCEL,0,500);r.cancel_action_id=canceled;
    assert(amr_lift_runtime_enqueue(&r)==AMR_OK);tick();
    for(unsigned i=0;i<400 && status.action.result==MECHANISM_ACCEPTED;i++){tick();}
    assert(status.action.result==MECHANISM_CANCELED && status.drive_target==0);
    assert(status.feedback.stopped_confirmed && status.feedback.holding_verified);
    puts("extended lift: HOME, 65mm bidirectional travel, 2/5/10mm_s, bounds and cancel passed (ideal plant)");
    return 0;
}
