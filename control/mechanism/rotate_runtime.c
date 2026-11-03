#include "rotate_runtime.h"
#include "bms_status.h"
#include "startup_supervisor.h"
#include "lift_runtime.h"
#include "critical.h"
#include <limits.h>
#include <string.h>

static rotate_action_t s_action;
static rotate_runtime_config_t s_config;
static rotate_runtime_status_t s_status;
static lift_powered_hold_t s_hold;
static mechanism_action_request_t s_motion,s_control;
static bool s_initialized,s_online,s_have_motion,s_have_control,s_zero;
static bool s_have_encoder,s_auto_attempted;
static uint32_t s_session,s_seen_session,s_last_raw;
static int64_t s_encoder;
static amr_time_us_t s_stop_at,s_encoder_at;
static uint32_t s_startup_epoch,s_recovery_epoch;
static bool s_recovery_pending;
static bool s_velocity_enabled;
static int64_t s_velocity_target;
void amr_rotate_runtime_velocity(bool enabled,int64_t udeg_s)
{s_velocity_enabled=enabled;s_velocity_target=udeg_s;}
static bool fresh(amr_time_us_t n,amr_time_us_t t,uint32_t ttl)
{return amr_time_reached(n,t) && amr_time_diff(n,t)<ttl;}
amr_rc_t amr_rotate_runtime_init(const rotate_runtime_config_t *p,uint32_t boot,amr_time_us_t n)
{
    if(p==NULL){return AMR_ERR_PARAM;}s_config=*p;
    s_velocity_enabled=false;s_velocity_target=0;
    const amr_rc_t rc=amr_rotate_action_init(&s_action,&p->action,boot,n);
    const amr_rc_t hold_rc=amr_lift_powered_hold_init(&s_hold,&p->powered_hold);
    memset(&s_status,0,sizeof(s_status));s_status.action=s_action.status;
    int32_t zero=0;
    s_status.motion_configured=rc==AMR_OK && hold_rc==AMR_OK && p->motion_enabled &&
        p->counts_per_turn>0 && p->scale.positive_drive_sign==-1 &&
        amr_mechanism_action_drive_units(&p->scale,0,&zero)==AMR_OK;
    s_status.submission_rc=AMR_ERR_NOT_READY;
    s_initialized=true;s_online=s_have_motion=s_have_control=s_zero=false;
    s_have_encoder=s_auto_attempted=false;s_session=s_seen_session=0;
    s_startup_epoch=amr_startup_action_epoch();
    s_recovery_epoch=amr_startup_recovery_epoch();
    s_recovery_pending=false;
    s_status.recovery_epoch=s_recovery_epoch;
    s_encoder=0;s_stop_at=n;s_encoder_at=0;s_last_raw=0;
    return rc;
}
void amr_rotate_runtime_set_online(bool online)
{
    amr_critical_enter();
    if(s_online!=online){
        s_session++;s_online=online;s_status.online=online;
        s_status.session_generation=s_session;
        if(!online){
            if(!s_config.local_home_without_agent || s_motion.op!=MECHANISM_HOME){s_have_motion=false;}
            s_have_control=false;
        }
    }
    amr_critical_exit();
}
amr_rc_t amr_rotate_runtime_enqueue(const mechanism_action_request_t *r)
{
    if(r==NULL || (unsigned)r->op>MECHANISM_CANCEL){return AMR_ERR_PARAM;}
    const bool control=r->op==MECHANISM_CANCEL || r->op==MECHANISM_STOP;
    amr_rc_t rc=AMR_OK;amr_critical_enter();
    if(!s_initialized || (!s_online && !(s_config.local_home_without_agent && r->op==MECHANISM_HOME)) || (!control &&
       (!s_status.motion_configured || !s_status.motion_permitted))){rc=AMR_ERR_NOT_READY;}
    else if(!control && !amr_startup_command_allowed(
        r->op==MECHANISM_HOME?SS_P_ROTATE_HOME:SS_P_ROTATE_POSITION,r->accepted_at,0u)){
        rc=AMR_ERR_NOT_READY;
    }
    else if(r->boot_generation!=s_status.action.boot_generation || r->action_id==0){rc=AMR_ERR_PARAM;}
    else if(!control && (r->speed_limit<=0 || r->speed_limit>s_config.action.max_speed ||
        (r->op==MECHANISM_POSITION && (r->target < -359000000LL || r->target>359000000LL)))){rc=AMR_ERR_RANGE;}
    else if(control && s_have_control){rc=AMR_ERR_BUSY;}
    else if(!control && (s_have_motion || s_have_control || s_status.action.result==MECHANISM_ACCEPTED)){rc=AMR_ERR_BUSY;}
    else if(control){s_control=*r;s_have_control=true;}
    else{s_motion=*r;s_have_motion=true;}
    amr_critical_exit();return rc;
}
static bool capture_encoder(const amr_motor_status_t *m,amr_time_us_t n,int64_t *position)
{
    if(m==NULL || !m->fb_seen || !fresh(n,m->last_fb,s_config.action.feedback_ttl_us) ||
       s_config.counts_per_turn<=0){return false;}
    const uint32_t raw=(uint32_t)m->position_inc;
    if(!s_have_encoder){s_last_raw=raw;s_encoder_at=m->last_fb;s_have_encoder=true;}
    else if(m->last_fb!=s_encoder_at){
        if(!fresh(m->last_fb,s_encoder_at,s_config.action.feedback_ttl_us)){
            s_have_encoder=false;s_encoder=0;return false;
        }
        const uint32_t diff=raw-s_last_raw;
        const int64_t delta=diff<=INT32_MAX?(int64_t)diff:(int64_t)diff-4294967296LL;
        const int64_t max_delta=(int64_t)s_config.counts_per_turn*
            (s_config.action.max_feedback_speed*amr_time_diff(m->last_fb,s_encoder_at)/1000000+1000000)/AMR_ROTATE_TURN;
        if(delta>max_delta || delta < -max_delta){return false;}
        s_encoder-=delta;s_last_raw=raw;s_encoder_at=m->last_fb;
    }
    if(s_encoder>INT64_C(1000000000000) || s_encoder< -INT64_C(1000000000000)){return false;}
    *position=(s_encoder/s_config.counts_per_turn)*AMR_ROTATE_TURN+
        (s_encoder%s_config.counts_per_turn)*AMR_ROTATE_TURN/s_config.counts_per_turn;
    return true;
}
void amr_rotate_runtime_step(const amr_motor_status_t *m,const state_safety_t *s,
    const state_bms_t *b,bool allowed,bool ccw,bool cw,amr_time_us_t n,rotate_runtime_status_t *out)
{
    if(!s_initialized){if(out!=NULL){memset(out,0,sizeof(*out));}return;}
    static rotate_runtime_status_t next;
    mechanism_action_request_t motion,control;
    bool hm,hc,online;uint32_t session;
    amr_critical_enter();next=s_status;motion=s_motion;control=s_control;
    hm=s_have_motion;hc=s_have_control;s_have_motion=s_have_control=false;
    online=s_online;session=s_session;amr_critical_exit();
    const uint32_t startup_epoch=amr_startup_action_epoch();
    const uint32_t recovery_epoch=amr_startup_recovery_epoch();
    const bool startup_changed=startup_epoch!=s_startup_epoch;
    const bool local_home=s_config.local_home_without_agent && !s_action.status.homed;
    const bool changed=(!local_home && session!=s_seen_session) || startup_changed;s_seen_session=session;
    s_startup_epoch=startup_epoch;
    if(recovery_epoch!=s_recovery_epoch){
        if(s_recovery_epoch!=0u || recovery_epoch>1u){s_recovery_pending=true;}
        s_recovery_epoch=recovery_epoch;
    }
    if(startup_changed || s_recovery_pending){hm=hc=false;}
    const bool safe=s!=NULL && s->sampled && s->io_valid && fresh(n,s->stamp,100000) &&
        !s->estop && !s->bumper_front && !s->bumper_rear && !s->low_battery;
    const bool battery=!amr_bms_charging_inhibit(b,n);
    /* Only local HOME may run offline; ordinary motion needs an Agent. */
    allowed=allowed && safe && battery && (online || local_home) && next.motion_configured &&
        amr_startup_axis_allowed(MECHANISM_ROTATE,s_action.status.phase,n);
    next.motion_permitted=allowed && !changed;
    amr_lift_powered_hold_step(&s_hold,m,s_action.status.boot_generation,s_stop_at,n,&next.powered_hold);
    lift_holding_evidence_t hold={.observed=next.powered_hold.observed,.verified=true,
        .boot_generation=next.powered_hold.boot_generation,.stamp=next.powered_hold.stamp,
        .kind=LIFT_HOLD_POWERED_POSITION,.stop_at=s_stop_at};
    amr_lift_feedback_capture(m,s,&s_config.scale,s_action.status.boot_generation,s_stop_at,&hold,n,&next.feedback);
    next.feedback.velocity*=1000; /* Shared scale is mdeg; kernel is microdeg. */
    next.feedback.zero_active=s!=NULL && (s->di_bits&4u)!=0;
    int64_t position=0;
    if(!capture_encoder(m,n,&position)){next.feedback.position_valid=false;}
    else{next.feedback.position=position;}
    if(next.output_fault && !(s_recovery_pending && s_config.recover_output_on_local_reset)){
        next.feedback.faults|=0x80000000u;
    }
    if(s_recovery_pending && next.feedback.position_valid &&
       next.feedback.stopped_confirmed && next.feedback.holding_verified &&
       next.feedback.faults==0u){
        (void)amr_rotate_action_init(&s_action,&s_config.action,
            s_action.status.boot_generation,n);
        /* Reset is acknowledgement, never a second automatic HOME attempt. */
        s_auto_attempted=true;s_recovery_pending=false;
        if(s_config.recover_output_on_local_reset){next.output_fault=false;}
    }
    if(s_recovery_pending){allowed=false;next.motion_permitted=false;}
    const bool link_pause=!local_home && safe && battery && !s_recovery_pending && !next.output_fault &&
        amr_startup_link_pause_only(n) && (!online || changed ||
        !amr_startup_axis_allowed(MECHANISM_ROTATE,s_action.status.phase,n));
    /* Also cover the tick before the Supervisor sees fresh BMS charging.
     * The gate must still exclude every real safety/manual/driver block. */
    const bool charging_pause=(!battery && amr_startup_link_pause_only(n)) ||
        amr_startup_charging_pause_only(n);
    const bool safety_pause=s_config.local_home_without_agent && !allowed && !s_recovery_pending && !next.output_fault &&
        s_action.status.homed && next.feedback.position_valid && next.feedback.faults==0u;
    const bool normal_pause=safety_pause || link_pause || (safe && !s_recovery_pending &&
        !next.output_fault && charging_pause);
    if(normal_pause){hm=hc=false;}
    if(changed && !normal_pause){amr_rotate_action_step(&s_action,&next.feedback,false,n);}
    if(!hm && !hc && !s_auto_attempted && s_config.auto_home && allowed && !changed &&
       next.feedback.position_valid && next.feedback.stopped_confirmed && next.feedback.holding_verified &&
       next.feedback.faults==0 && s_action.status.result!=MECHANISM_ACCEPTED){
        s_auto_attempted=true;
        motion=(mechanism_action_request_t){.op=MECHANISM_HOME,.action_id=UINT32_MAX,
            .boot_generation=s_action.status.boot_generation,.speed_limit=s_config.action.scan_speed,
            .accepted_at=n,.timeout_us=120000000};hm=true;
    }
    if(hm){
        /* An explicit initial HOME also consumes the startup attempt. */
        if(motion.op==MECHANISM_HOME){s_auto_attempted=true;}
        next.submission_id=motion.action_id;
        next.submission_rc=amr_rotate_action_submit(&s_action,&motion,&next.feedback,allowed && !changed,n);
    }
    if(hc){
        next.submission_id=control.action_id;
        next.submission_rc=amr_rotate_action_submit(&s_action,&control,&next.feedback,allowed && !changed,n);
        if(next.submission_rc==AMR_OK){s_stop_at=n;s_zero=false;next.feedback.stopped_confirmed=next.feedback.holding_verified=false;}
    }
    if(normal_pause){amr_rotate_action_link_stop(&s_action,&next.feedback,n);}
    else if(s_velocity_enabled){amr_rotate_velocity_step(&s_action,&next.feedback,allowed && !changed,s_velocity_target,n);}
    else{amr_rotate_action_step(&s_action,&next.feedback,allowed && !changed,n);}
    if((s_action.status.velocity_intent>0 && !ccw) || (s_action.status.velocity_intent<0 && !cw)){
        amr_rotate_action_step(&s_action,&next.feedback,false,n);
    }
    next.drive_target=0;
    if(allowed && !changed && !s_action.status.stop_requested &&
       amr_mechanism_action_drive_units(&s_config.scale,s_action.status.velocity_intent/1000,&next.drive_target)!=AMR_OK){
        amr_rotate_action_step(&s_action,&next.feedback,false,n);next.drive_target=0;
    }
    next.action=s_action.status;
    next.remaining_udeg=s_action.absolute_target-next.feedback.position;
    next.entry_encoder=s_action.entry_encoder;next.exit_encoder=s_action.exit_encoder;
    next.center_encoder=s_action.center_encoder;next.auto_home_started=s_auto_attempted;
    next.begin_stop_check=false;
    amr_critical_enter();
    if(!local_home && (s_session!=session || !s_online)){next.drive_target=0;next.motion_permitted=false;}
    if(next.drive_target==0){if(!s_zero){s_stop_at=n;next.begin_stop_check=true;}s_zero=true;}
    else{s_zero=false;}
    if(!s_recovery_pending){next.recovery_epoch=s_recovery_epoch;}
    next.online=s_online;next.session_generation=s_session;s_status=next;
    if(out!=NULL){*out=next;}amr_critical_exit();
}
void amr_rotate_runtime_read(rotate_runtime_status_t *out)
{if(out!=NULL){amr_critical_enter();*out=s_status;amr_critical_exit();}}
void amr_rotate_runtime_report_output(int32_t target,amr_rc_t rc)
{
    amr_critical_enter();s_status.last_submitted_target=target;s_status.last_output_rc=rc;s_status.output_attempted=true;
    if(target!=0 && rc!=AMR_OK && rc!=AMR_ERR_BUSY){s_status.output_fault=true;}
    amr_critical_exit();
}
void amr_rotate_runtime_merge_state(const rotate_runtime_status_t *r,state_mechanism_t *s)
{
    if(r==NULL || s==NULL){return;}
    s->rotate.homed=r->action.homed;
    s->rotate.position_valid=r->action.position_valid && r->feedback.position_valid;
    /* Contract: cumulative CCW-positive mrad, not command sign/direction. */
    /* Divide first: cumulative angles can exceed the old ~8h multiplication
     * range even while their milliradian result still fits the legacy field. */
    const int64_t mrad=(r->action.position/180000000000LL)*3141593LL+
        (r->action.position%180000000000LL)*3141593LL/180000000000LL;
    if(mrad<INT32_MIN || mrad>INT32_MAX){s->rotate.position_valid=false;}
    s->rotate.position=s->rotate.position_valid?(int32_t)mrad:0;
    if(r->action.phase==MECHANISM_FAULT){s->rotate.status_valid=true;s->rotate.state=4;
        s->rotate.fault_code=(uint16_t)(0x8000u+(unsigned)r->action.reason);}
    else if(r->action.result==MECHANISM_ACCEPTED && r->action.phase>=MECHANISM_HOME_CLEAR &&
        r->action.phase<=MECHANISM_HOME_FINE){s->rotate.status_valid=r->feedback.position_valid;s->rotate.state=3;}
}
