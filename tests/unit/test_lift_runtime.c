#include "lift_runtime.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
/* Simulated commissioning values, not hardware-approved dynamics/holding. */
static const lift_runtime_config_t cfg={
    .action={.calibrated=true,.home_active_edge=true,.maximum=72000,
        .max_speed=10000,.acceleration=10000,.deceleration=10000,
        .home_fast_speed=2000,.home_fine_speed=500,.home_exit_speed=1000,
        .home_max_travel=72000,.home_exit_max_travel=5000,.home_fine_max_travel=5000,
        .position_tolerance=5000,.position_stop_window=500,.home_tolerance=50,
        .standstill_speed=10,.feedback_ttl_us=100000,.home_stage_timeout_us=60000000,
        .home_exit_timeout_us=20000000,.home_fine_timeout_us=20000000,
        .stop_timeout_us=2000000,.debounce_us=20000,.settle_us=30000},
    .scale={true,5360,65536,17476,-1},.holding_contract_validated=true,
    .required_holding_kind=LIFT_HOLD_MECHANICAL_VERIFIED};
static amr_motor_status_t motor;
static state_safety_t safety;
static lift_holding_evidence_t hold;
static lift_runtime_status_t runtime;
static uint32_t now;
static void samples(void)
{
    motor.last_alive=motor.last_fb=motor.last_sw=motor.last_target_cmd=now;
    safety.stamp=hold.stamp=now;
}
static void tick(void)
{
    now+=10000;samples();
    amr_lift_runtime_step(&motor,&safety,true,true,true,&hold,now,&runtime);
}
static mechanism_action_request_t request(mechanism_op_t op,uint32_t id)
{
    return (mechanism_action_request_t){.op=op,.action_id=id,.boot_generation=7,
        .speed_limit=2000,.accepted_at=now,.timeout_us=120000000};
}
static void reset(void)
{
    now=1000000;
    memset(&motor,0,sizeof(motor));memset(&safety,0,sizeof(safety));
    motor.state=AMR_MOTOR_ST_READY;motor.online=motor.fb_seen=motor.sw_seen=true;
    motor.target_cmd_seen=true;motor.status_word=0x5637;motor.position_inc=-65536;
    motor.mode_actual=3;
    safety.sampled=safety.io_valid=true;
    hold=(lift_holding_evidence_t){true,true,7,now,LIFT_HOLD_MECHANICAL_VERIFIED,0};samples();
    assert(amr_lift_runtime_init(&cfg,7,now)==AMR_OK);
    amr_lift_runtime_set_online(true);tick();assert(runtime.drive_target==0);
    tick();assert(runtime.feedback.stopped_confirmed && runtime.feedback.holding_verified);
}
static void feedback_evidence(void)
{
    reset();mechanism_action_feedback_t f;
    amr_lift_feedback_capture(&motor,&safety,&cfg.scale,7,now-1,&hold,now,&f);
    assert(f.position_valid && f.position==5360 && f.stopped_confirmed && f.holding_verified);
    motor.target_cmd_seen=false;
    amr_lift_feedback_capture(&motor,&safety,&cfg.scale,7,now-1,&hold,now,&f);
    assert(f.position_valid && !f.stopped_confirmed && !f.holding_verified);
    motor.target_cmd_seen=true;motor.last_target_cmd=now-100000;
    amr_lift_feedback_capture(&motor,&safety,&cfg.scale,7,now-200000,&hold,now,&f);
    assert(!f.stopped_confirmed);
    samples();motor.velocity=1; /* Converted speed truncates to zero. */
    amr_lift_feedback_capture(&motor,&safety,&cfg.scale,7,now-1,&hold,now,&f);
    assert(f.velocity==0 && !f.stopped_confirmed);
    motor.velocity=-97813;
    amr_lift_feedback_capture(&motor,&safety,&cfg.scale,7,now-1,&hold,now,&f);
    assert(f.velocity==499);
    motor.velocity=0;hold.boot_generation=8;
    amr_lift_feedback_capture(&motor,&safety,&cfg.scale,7,now-1,&hold,now,&f);
    assert(f.stopped_confirmed && !f.holding_verified);
    hold.boot_generation=7;hold.stamp=now-100000;
    amr_lift_feedback_capture(&motor,&safety,&cfg.scale,7,now-1,&hold,now,&f);
    assert(!f.holding_verified);
    samples();
    amr_lift_feedback_capture(&motor,&safety,&cfg.scale,7,now,&hold,now,&f);
    assert(!f.stopped_confirmed); /* Same timestamp cannot prove causal order. */
}
static void stale_inputs(void)
{
    reset();mechanism_action_feedback_t f;
    motor.last_fb=now-100000;
    amr_lift_feedback_capture(&motor,&safety,&cfg.scale,7,now-1,&hold,now,&f);
    assert(!f.position_valid && !f.stopped_confirmed && f.lower_valid);
    samples();motor.last_sw=now-1500000;
    amr_lift_feedback_capture(&motor,&safety,&cfg.scale,7,now-1,&hold,now,&f);
    assert(!f.position_valid);
    samples();safety.stamp=now+1;
    amr_lift_feedback_capture(&motor,&safety,&cfg.scale,7,now-1,&hold,now,&f);
    assert(f.position_valid && !f.lower_valid && !f.zero_sensor_valid);
    samples();motor.status_word=0x4231;
    amr_lift_feedback_capture(&motor,&safety,&cfg.scale,7,now-1,&hold,now,&f);
    assert(!f.position_valid);
}
static void admission_and_hold_gate(void)
{
    reset();lift_runtime_config_t missing=cfg;missing.holding_contract_validated=false;
    assert(amr_lift_runtime_init(&missing,7,now)==AMR_OK);
    amr_lift_runtime_set_online(true);tick();tick();
    mechanism_action_request_t r=request(MECHANISM_HOME,1);
    assert(amr_lift_runtime_enqueue(&r)==AMR_ERR_NOT_READY);
    reset();hold.verified=false;r=request(MECHANISM_HOME,1);
    assert(amr_lift_runtime_enqueue(&r)==AMR_OK);tick();
    assert(runtime.submission_rc==AMR_ERR_NOT_READY && runtime.drive_target==0);
    hold.verified=true;r=request(MECHANISM_HOME,2);
    assert(amr_lift_runtime_enqueue(&r)==AMR_OK);tick();
    assert(runtime.submission_rc==AMR_OK && runtime.action.phase==MECHANISM_HOME_SEEK);
    assert(runtime.drive_target>0); /* Down is raw positive. */
    r=request(MECHANISM_POSITION,3);
    assert(amr_lift_runtime_enqueue(&r)==AMR_ERR_BUSY);
}
static void cancel_before_output_and_new_stop_evidence(void)
{
    reset();mechanism_action_request_t home=request(MECHANISM_HOME,1);
    mechanism_action_request_t cancel=request(MECHANISM_CANCEL,2);cancel.cancel_action_id=1;
    assert(amr_lift_runtime_enqueue(&home)==AMR_OK);
    assert(amr_lift_runtime_enqueue(&cancel)==AMR_OK);tick();
    assert(runtime.drive_target==0 && runtime.begin_stop_check);
    assert(runtime.action.result==MECHANISM_ACCEPTED && runtime.action.interrupted_action_id==1);
    hold.verified=false;
    for(unsigned i=0;i<5;i++){tick();assert(runtime.action.result==MECHANISM_ACCEPTED);}
    hold.verified=true;for(unsigned i=0;i<5;i++){tick();}
    assert(runtime.action.result==MECHANISM_CANCELED);
    assert(runtime.action.interrupted_result==MECHANISM_CANCELED);
    assert(!runtime.action.homed);
}
static void disconnect_no_resume(void)
{
    reset();mechanism_action_request_t r=request(MECHANISM_HOME,1);
    assert(amr_lift_runtime_enqueue(&r)==AMR_OK);tick();assert(runtime.drive_target>0);
    const uint32_t generation=runtime.session_generation;
    amr_lift_runtime_set_online(false);amr_lift_runtime_read(&runtime);
    assert(!runtime.online && runtime.session_generation!=generation);
    amr_lift_runtime_set_online(true);tick();
    assert(runtime.online && runtime.session_generation!=generation);
    assert(runtime.drive_target==0 && runtime.action.phase==MECHANISM_STOPPING);
    assert(runtime.action.reason==MECHANISM_REASON_SAFETY);
    assert(!runtime.action.homed);
    for(unsigned i=0;i<10;i++){tick();assert(runtime.drive_target==0);}
    assert(runtime.action.result==MECHANISM_FAILED);
    reset();r=request(MECHANISM_HOME,2);assert(amr_lift_runtime_enqueue(&r)==AMR_OK);
    amr_lift_runtime_set_online(false);tick();
    assert(runtime.action.action_id==0 && runtime.drive_target==0);
    assert(amr_lift_runtime_enqueue(&r)==AMR_ERR_NOT_READY);
}
static void directional_and_safety_gate(void)
{
    reset();safety.di_bits=2; /* On lower switch: HOME must leave upward. */
    mechanism_action_request_t r=request(MECHANISM_HOME,1);
    assert(amr_lift_runtime_enqueue(&r)==AMR_OK);tick();
    assert(runtime.action.phase==MECHANISM_HOME_CLEAR && runtime.drive_target<0);
    now+=10000;samples();
    amr_lift_runtime_step(&motor,&safety,true,false,true,&hold,now,&runtime);
    assert(runtime.drive_target==0 && runtime.action.phase==MECHANISM_STOPPING);
    reset();r=request(MECHANISM_HOME,2);assert(amr_lift_runtime_enqueue(&r)==AMR_OK);tick();
    safety.estop=true;tick();
    assert(runtime.drive_target==0 && runtime.action.reason==MECHANISM_REASON_SAFETY);
}
static void state_and_wrap(void)
{
    reset();state_mechanism_t state={0};
    amr_lift_runtime_merge_state(&runtime,&state);
    assert(!state.lift.homed && !state.lift.position_valid);
    runtime.action=(mechanism_action_status_t){.homed=true,.position_valid=true,.position=23599};
    amr_lift_runtime_merge_state(&runtime,&state);
    assert(state.lift.homed && state.lift.position_valid && state.lift.position==23);
    runtime.feedback.position_valid=false;amr_lift_runtime_merge_state(&runtime,&state);
    assert(!state.lift.position_valid && state.lift.position==0);
    now=500;samples();motor.last_fb=UINT32_MAX-100;
    motor.last_target_cmd=UINT32_MAX-200;hold.stamp=UINT32_MAX-100;
    mechanism_action_feedback_t f;
    amr_lift_feedback_capture(&motor,&safety,&cfg.scale,7,UINT32_MAX-1000,&hold,now,&f);
    assert(f.position_valid && f.stopped_confirmed && f.holding_verified);
}
static void output_admission_is_not_execution(void)
{
    reset();mechanism_action_request_t r=request(MECHANISM_HOME,1);
    assert(amr_lift_runtime_enqueue(&r)==AMR_OK);tick();assert(runtime.drive_target>0);
    amr_lift_runtime_report_output(runtime.drive_target,AMR_ERR_BUSY);tick();
    assert(runtime.drive_target>0 && !runtime.output_fault);
    amr_lift_runtime_report_output(runtime.drive_target,AMR_ERR_IO);tick();
    assert(runtime.drive_target==0 && runtime.output_fault);
    assert(runtime.action.reason==MECHANISM_REASON_DEVICE);
    amr_lift_runtime_report_output(0,AMR_OK);tick();
    assert(runtime.output_fault && runtime.drive_target==0);
}
static void explicit_holding_kind(void)
{
    reset();hold.kind=LIFT_HOLD_POWERED_POSITION;tick();
    assert(!runtime.feedback.holding_verified);
    reset();lift_runtime_config_t powered=cfg;
    powered.required_holding_kind=LIFT_HOLD_POWERED_POSITION;
    powered.powered_hold=(lift_powered_hold_config_t){100000,1500000,30000,2};
    assert(amr_lift_runtime_init(&powered,7,now)==AMR_OK);
    amr_lift_runtime_set_online(true);
    hold.verified=false; /* Internal observation, never fabricated external brake proof. */
    for(unsigned i=0;i<6;i++){tick();}
    assert(runtime.powered_hold.observed && runtime.feedback.holding_verified);
    for(unsigned i=0;i<870000u;i++){
        tick();assert(runtime.drive_target==0 && runtime.feedback.stopped_confirmed &&
                      runtime.feedback.holding_verified);
    }
    powered.holding_contract_validated=false;
    assert(amr_lift_runtime_init(&powered,7,now)==AMR_OK);
    amr_lift_runtime_set_online(true);for(unsigned i=0;i<6;i++){tick();}
    assert(runtime.powered_hold.observed && !runtime.motion_configured &&
        !runtime.feedback.holding_verified && runtime.drive_target==0);
}
static void powered_evidence_interval_binding(void)
{
    reset();mechanism_action_feedback_t f;
    const uint32_t edge=1000000;now=UINT32_C(0x90000000);samples();
    hold.kind=LIFT_HOLD_POWERED_POSITION;hold.stop_at=edge;
    amr_lift_feedback_capture(&motor,&safety,&cfg.scale,7,edge,&hold,now,&f);
    assert(f.stopped_confirmed && f.holding_verified);
    hold.stop_at=edge+1;
    amr_lift_feedback_capture(&motor,&safety,&cfg.scale,7,edge,&hold,now,&f);
    assert(!f.stopped_confirmed && !f.holding_verified);
    hold.stop_at=edge;hold.stamp=now-1;
    amr_lift_feedback_capture(&motor,&safety,&cfg.scale,7,edge,&hold,now,&f);
    assert(!f.stopped_confirmed);
    samples();hold.boot_generation=8;
    amr_lift_feedback_capture(&motor,&safety,&cfg.scale,7,edge,&hold,now,&f);
    assert(!f.stopped_confirmed);
    hold.boot_generation=7;motor.target_cmd=1;
    amr_lift_feedback_capture(&motor,&safety,&cfg.scale,7,edge,&hold,now,&f);
    assert(!f.stopped_confirmed);
    motor.target_cmd=0;motor.last_target_cmd=now-100000;
    amr_lift_feedback_capture(&motor,&safety,&cfg.scale,7,edge,&hold,now,&f);
    assert(!f.stopped_confirmed);
    samples();
    amr_lift_feedback_capture(&motor,&safety,&cfg.scale,7,now,&hold,now,&f);
    assert(!f.stopped_confirmed); /* Previous interval cannot prove a new STOP. */
}
int main(void)
{
    feedback_evidence();stale_inputs();admission_and_hold_gate();
    cancel_before_output_and_new_stop_evidence();disconnect_no_resume();
    directional_and_safety_gate();state_and_wrap();
    output_admission_is_not_execution();
    explicit_holding_kind();powered_evidence_interval_binding();
    puts("lift_runtime: 9 safety and handoff scenarios passed");return 0;
}
