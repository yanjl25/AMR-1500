#include "rotate_runtime.h"
#include "../../config/rotate_config.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
static amr_motor_status_t motor;
static state_safety_t safety;
static state_bms_t battery;
static rotate_runtime_status_t runtime;
static amr_time_us_t now;
static void tick(bool allowed)
{
    now+=10000;
    motor.last_alive=motor.last_fb=motor.last_sw=motor.last_target_cmd=now;
    safety.stamp=battery.sample_stamp=now;
    amr_rotate_runtime_step(&motor,&safety,&battery,allowed,true,true,now,&runtime);
}
static void reset(bool enabled,bool auto_home)
{
    now=1000000;memset(&motor,0,sizeof(motor));memset(&safety,0,sizeof(safety));
    memset(&battery,0,sizeof(battery));
    motor.state=AMR_MOTOR_ST_READY;motor.online=motor.fb_seen=motor.sw_seen=true;
    motor.target_cmd_seen=true;motor.status_word=0x5637;motor.mode_actual=3;
    safety.sampled=safety.io_valid=true;
    battery.online=battery.data_valid=battery.have_sample=true;
    battery.pack_ma=500;battery.sample_ttl=1000000;
    rotate_runtime_config_t p=amr_rotate_config;p.motion_enabled=enabled;p.auto_home=auto_home;
    assert(amr_rotate_runtime_init(&p,1,now)==AMR_OK);
    amr_rotate_runtime_set_online(true);
    for(unsigned i=0;i<60;i++){tick(true);}
}
static mechanism_action_request_t home(uint32_t id)
{
    return (mechanism_action_request_t){.op=MECHANISM_HOME,.action_id=id,.boot_generation=1,
        .speed_limit=5000000,.accepted_at=now,.timeout_us=120000000};
}
static void readonly_and_charge(void)
{
    reset(false,true);mechanism_action_request_t r=home(1);
    assert(!runtime.motion_configured && !runtime.auto_home_started && runtime.drive_target==0);
    assert(amr_rotate_runtime_enqueue(&r)==AMR_ERR_NOT_READY);
    reset(true,false);assert(runtime.feedback.stopped_confirmed && runtime.feedback.holding_verified);
    battery.charging=true;tick(true);r=home(1);
    assert(!runtime.motion_permitted && amr_rotate_runtime_enqueue(&r)==AMR_ERR_NOT_READY);
    battery.charging=false;battery.pack_ma=-1;tick(true);assert(!runtime.motion_permitted);
    battery.pack_ma=500;tick(true);r=home(1);
    assert(amr_rotate_runtime_enqueue(&r)==AMR_OK);
    tick(true);assert(runtime.drive_target<0); /* CCW maps to negative raw drive. */
    battery.charging=true;tick(true);
    assert(runtime.drive_target==0 && runtime.action.reason==MECHANISM_REASON_SAFETY);
}
static void startup_and_reconnect(void)
{
    reset(true,true);
    assert(runtime.auto_home_started && runtime.action.action_id==UINT32_MAX);
    assert(runtime.drive_target<0);
    const uint32_t session=runtime.session_generation;
    amr_rotate_runtime_set_online(false);amr_rotate_runtime_set_online(true);tick(true);
    assert(runtime.session_generation!=session && runtime.drive_target==0);
    assert(runtime.action.reason==MECHANISM_REASON_SAFETY && !runtime.action.homed);
    for(unsigned i=0;i<200;i++){tick(true);assert(runtime.drive_target==0);}
    assert(runtime.action.result==MECHANISM_FAILED);
    /* Invalidating feedback or reconnecting must not schedule startup again. */
    amr_rotate_runtime_set_online(false);tick(true);
    amr_rotate_runtime_set_online(true);tick(true);
    assert(runtime.action.action_id==UINT32_MAX && runtime.action.result==MECHANISM_FAILED);
}
static void cancel_and_output_failure(void)
{
    reset(true,false);mechanism_action_request_t r=home(1);
    assert(amr_rotate_runtime_enqueue(&r)==AMR_OK);
    mechanism_action_request_t c={.op=MECHANISM_CANCEL,.action_id=2,.boot_generation=1,
        .cancel_action_id=1,.accepted_at=now,.timeout_us=5000000};
    assert(amr_rotate_runtime_enqueue(&c)==AMR_OK);tick(true);
    assert(runtime.drive_target==0 && runtime.action.interrupted_action_id==1);
    assert(!runtime.feedback.stopped_confirmed && !runtime.feedback.holding_verified);
    for(unsigned i=0;i<100;i++){tick(true);}
    assert(runtime.action.result==MECHANISM_CANCELED && !runtime.action.homed);
    reset(true,false);r=home(3);assert(amr_rotate_runtime_enqueue(&r)==AMR_OK);tick(true);
    amr_rotate_runtime_report_output(runtime.drive_target,AMR_ERR_BUSY);tick(true);
    assert(!runtime.output_fault);
    amr_rotate_runtime_report_output(runtime.drive_target,AMR_ERR_IO);tick(true);
    assert(runtime.output_fault && runtime.drive_target==0 && runtime.action.reason==MECHANISM_REASON_DEVICE);
}
static void encoder_wrap_and_gap(void)
{
    reset(true,false);
    /* Reinitialize at signed wrap, while preserving the raw counter. */
    motor.position_inc=INT32_MIN+10;
    rotate_runtime_config_t p=amr_rotate_config;p.motion_enabled=true;p.auto_home=false;
    assert(amr_rotate_runtime_init(&p,1,now)==AMR_OK);amr_rotate_runtime_set_online(true);tick(true);
    motor.position_inc=INT32_MAX-10;tick(true);
    assert(runtime.feedback.position_valid && runtime.feedback.position>0 && runtime.feedback.position<10000);
    now+=100000;tick(true);assert(!runtime.feedback.position_valid);
    tick(true);assert(runtime.feedback.position_valid && !runtime.action.homed);
}
int main(void)
{
    {
        rotate_runtime_status_t large={.action={.homed=true,.position_valid=true,
            .position=INT64_C(100000000000000)},.feedback={.position_valid=true}};
        state_mechanism_t state={0};amr_rotate_runtime_merge_state(&large,&state);
        assert(state.rotate.position_valid && state.rotate.position==1745329444);
        large.action.position=-large.action.position;amr_rotate_runtime_merge_state(&large,&state);
        assert(state.rotate.position_valid && state.rotate.position==-1745329444);
        large.action.position=INT64_C(200000000000000);amr_rotate_runtime_merge_state(&large,&state);
        assert(!state.rotate.position_valid);
    }
    readonly_and_charge();startup_and_reconnect();cancel_and_output_failure();encoder_wrap_and_gap();
    reset(true,false);
    for(unsigned i=0;i<870000u;i++){
        tick(true);assert(runtime.drive_target==0 && runtime.feedback.stopped_confirmed &&
                          runtime.feedback.holding_verified);
    }
    amr_rotate_runtime_set_online(false);tick(false);
    for(unsigned i=0;i<100;i++){tick(false);}
    assert(runtime.feedback.stopped_confirmed && runtime.feedback.holding_verified && !runtime.online);
    puts("rotate_runtime: readonly/charging/startup/session/cancel/output/wrap/gap passed");return 0;
}
