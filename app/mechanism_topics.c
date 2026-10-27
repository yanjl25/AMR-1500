#include "mechanism_topics.h"
#include "velocity_topics.h"
#include "lift_runtime.h"
#include "rotate_runtime.h"
#include "startup_supervisor.h"
#include "safety_supervisor.h"
#include "critical.h"
#include "../config/lift_vehicle_config.h"
#include "../config/rotate_config.h"
static mechanism_boot_t s_boot;
static bool s_initialized;
void amr_mechanism_topics_read(mechanism_boot_t *out)
{if(out!=NULL){amr_critical_enter();*out=s_boot;amr_critical_exit();}}
bool amr_mechanism_topics_local_allowed(void)
{bool ok;amr_critical_enter();ok=s_boot.phase!=MB_FAULT;amr_critical_exit();return ok;}
void amr_mechanism_topics_tick(amr_time_us_t now)
{
    static lift_runtime_status_t lift;
    static rotate_runtime_status_t rotate;
    mechanism_boot_t next;
    amr_lift_runtime_read(&lift);amr_rotate_runtime_read(&rotate);
    if(!s_initialized){amr_mechanism_boot_init(&s_boot);s_initialized=true;}
    amr_mechanism_topics_read(&next);
    mechanism_boot_input_t in={
        .permitted=amr_safety_motion_enabled() && amr_startup_permitted(SS_P_LIFT_HOME|SS_P_ROTATE_HOME,now),
        .online=lift.online && rotate.online,.recovery_epoch=amr_startup_recovery_epoch(),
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
    const bool ready=next.phase==MB_READY;
    const amr_velocity_reject_t reason=next.phase==MB_FAULT?VT_REJECT_RECOVERY:
        next.phase==MB_HOME_LIFT || next.phase==MB_HOME_ROTATE?VT_REJECT_HOME:VT_REJECT_NOT_READY;
    amr_velocity_topics_ready(ready,reason,now);
    amr_mechanism_velocity_t target={0};
    amr_velocity_channel_status_t channels[2];
    if(ready){(void)amr_velocity_topics_read(now,&target);}
    amr_velocity_topics_status(now,channels);
    amr_lift_runtime_velocity(ready,target.lift_um_s,channels[1].received);
    amr_rotate_runtime_velocity(ready,target.rotate_udeg_s);
    amr_critical_enter();s_boot=next;amr_critical_exit();
}
