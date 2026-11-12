#include "mechanism_topics.h"
#include "velocity_topics.h"
#include "lift_runtime.h"
#include "rotate_runtime.h"
#include "startup_supervisor.h"
#include "safety_supervisor.h"
#include "state_snapshot.h"
#include "bms_status.h"
#include "critical.h"
#include "../config/lift_vehicle_config.h"
#include "../config/rotate_config.h"
static mechanism_boot_t s_boot;
static bool s_initialized;
static uint32_t s_fault_resets;
static amr_mechanism_fault_snapshot_t s_first_fault;
bool amr_mechanism_topics_fault_read(amr_mechanism_fault_snapshot_t *out)
{
    if(out==NULL){return false;}
    amr_critical_enter();*out=s_first_fault;amr_critical_exit();return out->valid;
}
static void record_fault(mechanism_boot_phase_t previous,const mechanism_boot_t *next,
    const mechanism_boot_input_t *in,const amr_startup_status_t *gate,amr_time_us_t now)
{
    if(previous==MB_FAULT || next->phase!=MB_FAULT){return;}
    ++s_first_fault.events;
    if(s_first_fault.valid){return;}
    static state_snapshot_t state;
    static amr_motor_status_t motor;
    amr_mechanism_fault_snapshot_t *f=&s_first_fault;
    state_snapshot_read(&state);
    f->stamp_us=now;f->previous_init_state=(uint32_t)previous;f->init_reason=next->reason;
    f->startup_state=(uint32_t)gate->decision.state;f->startup_blocks=gate->decision.blocks;
    f->startup_permits=gate->decision.permits;f->gate_age_us=amr_time_diff(now,gate->stamp);
    f->gate_fresh=gate->have_sample && f->gate_age_us<AMR_STARTUP_TTL_US;
    f->action_epoch=gate->action_epoch;f->recovery_epoch=in->recovery_epoch;
    f->permitted=in->permitted;f->agent_online=in->online;f->link_wait=in->link_wait;
    f->lift_feedback_valid=in->lift_feedback_valid;f->rotate_feedback_valid=in->rotate_feedback_valid;
    f->safety_latches=amr_safety_faults();f->di_bits=state.safety.di_bits;
    f->safety_age_us=amr_time_diff(now,state.safety.stamp);
    f->safety_valid=state.safety.sampled && state.safety.io_valid;
    f->bms_age_us=amr_time_diff(now,state.bms.sample_stamp);
    f->battery_current_ma=state.bms.pack_ma;f->charging_inhibit=amr_bms_charging_inhibit(&state.bms,now);
    for(unsigned role=0;role<4;role++){
        amr_critical_enter();amr_motor_read_status((amr_motor_role_t)role,&motor);amr_critical_exit();
        if(motor.online){f->motor_online_bits|=(uint8_t)(1u<<role);}
        if(motor.sw_seen){f->motor_status_seen_bits|=(uint8_t)(1u<<role);}
        if(motor.walk_release_inhibited){f->motor_release_bits|=(uint8_t)(1u<<role);}
        f->motor_state[role]=(uint8_t)motor.state;f->motor_mode[role]=motor.mode_actual;
        f->motor_status_word[role]=motor.status_word;f->motor_faults[role]=motor.faults;
        f->motor_status_age_us[role]=amr_time_diff(now,motor.last_sw);
        f->motor_alive_age_us[role]=amr_time_diff(now,motor.last_alive);
    }
    amr_critical_enter();f->valid=true;amr_critical_exit();
}
void amr_mechanism_topics_read(mechanism_boot_t *out)
{if(out!=NULL){amr_critical_enter();*out=s_boot;amr_critical_exit();}}
bool amr_mechanism_topics_local_allowed(void)
{bool ok;amr_critical_enter();ok=s_boot.phase!=MB_FAULT;amr_critical_exit();return ok;}
void amr_mechanism_topics_tick(amr_time_us_t now)
{
    static lift_runtime_status_t lift;
    static rotate_runtime_status_t rotate;
    static amr_startup_status_t gate;
    mechanism_boot_t next;
    amr_lift_runtime_read(&lift);amr_rotate_runtime_read(&rotate);
    if(!s_initialized){amr_mechanism_boot_init(&s_boot);s_initialized=true;}
    amr_mechanism_topics_read(&next);
    const mechanism_boot_phase_t previous=next.phase;
    amr_startup_read(&gate);
    mechanism_boot_input_t in={
        .resume_referenced=gate.reset_accepted!=s_fault_resets,
        .permitted=amr_safety_motion_enabled() && amr_startup_permitted(SS_P_LIFT_HOME|SS_P_ROTATE_HOME,now),
        .online=lift.online && rotate.online,.local_home_enabled=true,
        .recovery_epoch=amr_startup_recovery_epoch(),
        .link_wait=amr_safety_motion_enabled() && amr_startup_link_pause_only(now),
        .charging_wait=amr_safety_motion_enabled() && amr_startup_charging_pause_only(now),
        .rearmed=lift.recovery_epoch==amr_startup_recovery_epoch() && rotate.recovery_epoch==amr_startup_recovery_epoch(),
        .lift=lift.action,.rotate=rotate.action,
        .lift_stopped=lift.feedback.stopped_confirmed,.lift_holding=lift.feedback.holding_verified,
        .rotate_stopped=rotate.feedback.stopped_confirmed,.rotate_holding=rotate.feedback.holding_verified,
        .lift_feedback_valid=lift.feedback.position_valid && lift.feedback.faults==0 &&
            amr_time_diff(now,lift.feedback.sampled_at)<100000u,
        .rotate_feedback_valid=rotate.feedback.position_valid && rotate.feedback.faults==0 &&
            amr_time_diff(now,rotate.feedback.sampled_at)<100000u,
        .lift_submission=lift.submission_id,.lift_submission_rc=lift.submission_rc,
        .rotate_submission=rotate.submission_id,.rotate_submission_rc=rotate.submission_rc};
    amr_mechanism_boot_step(&next,&in,now);
    if(in.resume_referenced && next.phase==MB_READY){s_fault_resets=gate.reset_accepted;}
    if(next.phase==MB_FAULT){
        if(lift.output_fault || rotate.output_fault){next.reason=7;}
    }
    if(next.send_lift || next.send_rotate){
        mechanism_action_request_t req={.op=MECHANISM_HOME,.action_id=next.request_id,
            .boot_generation=next.send_rotate?rotate.action.boot_generation:lift.action.boot_generation,
            .speed_limit=next.send_rotate?amr_rotate_config.action.scan_speed:amr_lift_config.action.home_fast_speed,
            .accepted_at=now,.timeout_us=120000000u};
        const amr_rc_t rc=next.send_lift?amr_lift_runtime_enqueue(&req):amr_rotate_runtime_enqueue(&req);
        if(rc!=AMR_OK){next.phase=MB_FAULT;next.reason=next.send_lift?2:3;}
    }
    record_fault(previous,&next,&in,&gate,now);
    const bool ready=next.phase==MB_READY && in.permitted && lift.online && rotate.online && !in.charging_wait;
    const amr_velocity_reject_t reason=next.phase==MB_FAULT?VT_REJECT_RECOVERY:
        next.phase==MB_HOME_LIFT || next.phase==MB_HOME_ROTATE?VT_REJECT_HOME:VT_REJECT_NOT_READY;
    /* Keep the shared receiver live for chassis commands during a normal
     * charging pause. Mechanism permits remain off; runtime targets stay zero. */
    const bool charging_chassis_ready=next.phase==MB_READY && in.charging_wait &&
        lift.online && rotate.online && amr_startup_permitted(SS_P_CHASSIS,now);
    amr_velocity_topics_ready(ready || charging_chassis_ready,reason,now);
    amr_mechanism_velocity_t target={0};
    amr_velocity_channel_status_t channels[2];
    if(ready){(void)amr_velocity_topics_read(now,&target);}
    amr_velocity_topics_status(now,channels);
    amr_lift_runtime_velocity(ready,target.lift_um_s,channels[1].received);
    amr_rotate_runtime_velocity(ready,target.rotate_udeg_s);
    amr_critical_enter();s_boot=next;amr_critical_exit();
}
