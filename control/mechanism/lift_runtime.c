#include "lift_runtime.h"
#include "startup_supervisor.h"
#include "critical.h"
#include <limits.h>
#include <string.h>
static uint32_t s_startup_epoch, s_recovery_epoch;
static bool s_recovery_pending;

#define FEEDBACK_TTL_US 100000u
#define STATUS_TTL_US 1500000u
static mechanism_action_t s_action;
static lift_runtime_config_t s_config;
static mechanism_action_request_t s_motion, s_control;
static bool s_initialized, s_have_motion, s_have_control, s_online;
static uint32_t s_session, s_seen_session;
static amr_time_us_t s_stop_at;
static bool s_zero_interval;
static lift_runtime_status_t s_status;
static lift_powered_hold_t s_powered_hold;
static bool s_velocity_enabled;
static int64_t s_velocity_target;
static uint32_t s_velocity_generation;
void amr_lift_runtime_velocity(bool enabled,int64_t um_s,uint32_t generation)
{s_velocity_enabled=enabled;s_velocity_target=um_s;s_velocity_generation=generation;}

static bool fresh(amr_time_us_t now, amr_time_us_t stamp, uint32_t ttl)
{
    return amr_time_reached(now,stamp) && amr_time_diff(now,stamp)<ttl;
}
static bool after(amr_time_us_t stamp, amr_time_us_t boundary)
{
    return (int32_t)(stamp-boundary)>0;
}
void amr_lift_feedback_capture(const amr_motor_status_t *m,
    const state_safety_t *s, const mechanism_action_scale_t *scale,
    uint32_t boot, amr_time_us_t stop_at, const lift_holding_evidence_t *hold,
    amr_time_us_t now, mechanism_action_feedback_t *out)
{
    if(out==NULL){return;}
    memset(out,0,sizeof(*out));out->boot_generation=boot;
    if(s!=NULL && s->sampled && s->io_valid && fresh(now,s->stamp,FEEDBACK_TTL_US)){
        out->zero_sensor_valid=out->lower_valid=out->upper_valid=true;
        out->zero_active=out->lower_active=(s->di_bits&2u)!=0u;
        out->upper_active=(s->di_bits&1u)!=0u;
    }
    if(m==NULL){return;}
    out->faults=m->faults;
    if(m->state==AMR_MOTOR_ST_FAULT || (m->sw_seen && (m->status_word&8u)!=0u)){
        out->faults|=1u;
    }
    const bool healthy=m->online && m->state==AMR_MOTOR_ST_READY &&
        m->sw_seen && m->mode_actual==3 && fresh(now,m->last_sw,STATUS_TTL_US) &&
        (m->status_word&0x006fu)==0x0027u &&
        fresh(now,m->last_alive,AMR_MOTOR_ALIVE_TIMEOUT_US);
    if(!healthy || !m->fb_seen || !fresh(now,m->last_fb,FEEDBACK_TTL_US)){
        return;
    }
    out->sampled_at=m->last_fb;
    out->position_valid=amr_mechanism_action_feedback_units(scale,m->position_inc,
        m->velocity,&out->position,&out->velocity)==AMR_OK;
    /* Exact raw zero avoids sub-um conversion truncation hiding motion. */
    /* A stateful powered-hold observer also proves post-stop order across
     * long idle intervals and timer wraps. Bind it to boot, edge and sample;
     * an old or unrelated hold observation cannot substitute for causality. */
    const bool powered_causal=hold!=NULL && hold->kind==LIFT_HOLD_POWERED_POSITION &&
        hold->observed && hold->verified && hold->boot_generation==boot &&
        hold->stop_at==stop_at && hold->stamp==m->last_fb &&
        fresh(now,hold->stamp,FEEDBACK_TTL_US);
    out->stopped_confirmed=m->target_cmd_seen && m->target_cmd==0 &&
        fresh(now,m->last_target_cmd,FEEDBACK_TTL_US) &&
        (powered_causal || (after(m->last_target_cmd,stop_at) && after(m->last_fb,stop_at))) &&
        m->velocity==0;
    out->holding_verified=out->stopped_confirmed && hold!=NULL &&
        hold->observed && hold->verified && hold->boot_generation==boot &&
        fresh(now,hold->stamp,FEEDBACK_TTL_US) && (powered_causal || after(hold->stamp,stop_at));
}
amr_rc_t amr_lift_runtime_init(const lift_runtime_config_t *cfg,
    uint32_t boot, amr_time_us_t now)
{
    if(cfg==NULL || boot==0u){return AMR_ERR_PARAM;}
    s_config=*cfg;
    s_velocity_enabled=false;s_velocity_target=0;s_velocity_generation=0;
    const amr_rc_t rc=amr_mechanism_action_init(&s_action,MECHANISM_LIFT,&cfg->action,boot,now);
    /* Missing commissioning parameters are an intentional inhibited state. */
    s_initialized=true;s_have_motion=s_have_control=s_online=false;
    s_startup_epoch=amr_startup_action_epoch();
    s_recovery_epoch=amr_startup_recovery_epoch();
    s_recovery_pending=false;
    s_session=s_seen_session=0;s_stop_at=now;s_zero_interval=false;
    (void)amr_lift_powered_hold_init(&s_powered_hold,&cfg->powered_hold);
    memset(&s_status,0,sizeof(s_status));
    s_status.recovery_epoch=s_recovery_epoch;
    int32_t zero;
    s_status.motion_configured=rc==AMR_OK && cfg->holding_contract_validated &&
        (cfg->required_holding_kind==LIFT_HOLD_MECHANICAL_VERIFIED ||
         (cfg->required_holding_kind==LIFT_HOLD_POWERED_POSITION && s_powered_hold.configured)) &&
        amr_mechanism_action_drive_units(&cfg->scale,0,&zero)==AMR_OK;
    amr_mechanism_action_read(&s_action,&s_status.action);
    s_status.submission_rc=AMR_ERR_NOT_READY;
    return rc;
}
void amr_lift_runtime_set_online(bool online)
{
    amr_critical_enter();
    if(s_online!=online){
        s_session++;s_online=online;
        s_status.online=online;s_status.session_generation=s_session;
        /* Retain disconnect event even if reconnect occurs before next tick. */
        if(!online){
            if(!s_config.local_home_without_agent || s_motion.op!=MECHANISM_HOME){s_have_motion=false;}
            s_have_control=false;
        }
    }
    amr_critical_exit();
}
amr_rc_t amr_lift_runtime_enqueue(const mechanism_action_request_t *r)
{
    if(r==NULL || (unsigned)r->op>(unsigned)MECHANISM_CANCEL){return AMR_ERR_PARAM;}
    amr_rc_t rc=AMR_OK;
    const bool control=r->op==MECHANISM_STOP || r->op==MECHANISM_CANCEL;
    amr_critical_enter();
    if(!s_initialized || (!s_online && !(s_config.local_home_without_agent && r->op==MECHANISM_HOME))){rc=AMR_ERR_NOT_READY;}
    else if(!control && !amr_startup_command_allowed(
        r->op==MECHANISM_HOME?SS_P_LIFT_HOME:SS_P_LIFT_POSITION,r->accepted_at,0u)){
        rc=AMR_ERR_NOT_READY;
    }
    else if(r->boot_generation!=s_status.action.boot_generation || r->action_id==0u){rc=AMR_ERR_PARAM;}
    else if(!control && !s_status.motion_configured){rc=AMR_ERR_NOT_READY;}
    else if(!control && (r->speed_limit<=0 || r->speed_limit>s_config.action.max_speed ||
        (s_config.action.motion_guard_enabled && r->speed_limit<s_config.action.motion_min_speed) ||
        (r->op==MECHANISM_POSITION && (r->target<s_config.action.minimum || r->target>s_config.action.maximum)))){
        rc=AMR_ERR_RANGE;
    }
    else if(control && s_have_control){rc=AMR_ERR_BUSY;}
    else if(!control && (s_have_motion || s_have_control ||
        s_status.action.result==MECHANISM_ACCEPTED)){rc=AMR_ERR_BUSY;}
    else if(control){s_control=*r;s_have_control=true;}
    else{s_motion=*r;s_have_motion=true;}
    amr_critical_exit();return rc;
}
void amr_lift_runtime_step(const amr_motor_status_t *m, const state_safety_t *s,
    bool allowed, bool up, bool down, const lift_holding_evidence_t *holding,
    amr_time_us_t now, lift_runtime_status_t *out)
{
    if(!s_initialized){if(out!=NULL){memset(out,0,sizeof(*out));}return;}
    mechanism_action_request_t motion,control;
    bool have_motion,have_control,online;
    uint32_t session;
    lift_runtime_status_t next;
    amr_critical_enter();
    next=s_status;motion=s_motion;control=s_control;
    have_motion=s_have_motion;have_control=s_have_control;
    s_have_motion=s_have_control=false;online=s_online;session=s_session;
    amr_critical_exit();
    const uint32_t startup_epoch=amr_startup_action_epoch();
    const uint32_t recovery_epoch=amr_startup_recovery_epoch();
    const bool startup_changed=startup_epoch!=s_startup_epoch;
    const bool local_home=s_config.local_home_without_agent && !s_action.status.homed;
    const bool changed=(!local_home && session!=s_seen_session) || startup_changed;
    s_startup_epoch=startup_epoch;
    if(recovery_epoch!=s_recovery_epoch){
        if(s_recovery_epoch!=0u || recovery_epoch>1u){s_recovery_pending=true;}
        s_recovery_epoch=recovery_epoch;
    }
    if(startup_changed || s_recovery_pending){have_motion=have_control=false;}
    s_seen_session=session;
    const bool safety_ok=s!=NULL && s->sampled && s->io_valid &&
        fresh(now,s->stamp,FEEDBACK_TTL_US) && !s->estop && !s->bumper_front &&
        !s->bumper_rear && !s->low_battery;
    allowed=allowed && safety_ok && (online || local_home) && next.motion_configured &&
        amr_startup_axis_allowed(MECHANISM_LIFT,s_action.status.phase,now);
    if(changed || (!allowed && !s_zero_interval)){
        s_stop_at=now;s_zero_interval=false;
    }
    amr_lift_powered_hold_step(&s_powered_hold,m,s_action.status.boot_generation,
        s_stop_at,now,&next.powered_hold);
    lift_holding_evidence_t powered={.observed=next.powered_hold.observed,
        .verified=s_config.holding_contract_validated,
        .boot_generation=next.powered_hold.boot_generation,.stamp=next.powered_hold.stamp,
        .kind=LIFT_HOLD_POWERED_POSITION,.stop_at=s_stop_at};
    const lift_holding_evidence_t *evidence=holding;
    if(s_config.required_holding_kind==LIFT_HOLD_POWERED_POSITION){evidence=&powered;}
    if(evidence!=NULL && (s_config.required_holding_kind==LIFT_HOLD_UNSPECIFIED ||
       evidence->kind!=s_config.required_holding_kind)){evidence=NULL;}
    amr_lift_feedback_capture(m,s,&s_config.scale,s_action.status.boot_generation,
        s_stop_at,evidence,now,&next.feedback);
    if(next.output_fault && !(s_recovery_pending && s_config.recover_output_on_local_reset)){
        next.feedback.faults|=0x80000000u;
    }
    if(s_recovery_pending && next.feedback.position_valid &&
       next.feedback.stopped_confirmed && next.feedback.holding_verified &&
       next.feedback.faults==0u){
        (void)amr_mechanism_action_init(&s_action,MECHANISM_LIFT,&s_config.action,
            s_action.status.boot_generation,now);
        s_recovery_pending=false;
        if(s_config.recover_output_on_local_reset){next.output_fault=false;}
    }
    if(s_recovery_pending){allowed=false;}
    /* Communication/charging pauses are zero-only, not lost references.
     * Never apply them to safety/manual/driver blocks or bad feedback. */
    const bool link_pause=!local_home && safety_ok && !s_recovery_pending && !next.output_fault &&
        amr_startup_link_pause_only(now) && (!online || changed ||
        !amr_startup_axis_allowed(MECHANISM_LIFT,s_action.status.phase,now));
    /* Zero-only safety pause retains a trustworthy reference. Real feedback/
     * device faults still enter the kernel and invalidate it normally. */
    const bool safety_pause=s_config.local_home_without_agent && !allowed && !s_recovery_pending && !next.output_fault &&
        s_action.status.homed && next.feedback.position_valid && next.feedback.faults==0u;
    const bool normal_pause=safety_pause || link_pause || (safety_ok && !s_recovery_pending && !next.output_fault &&
        amr_startup_charging_pause_only(now));
    if(normal_pause){have_motion=have_control=false;}
    if(changed && !normal_pause){(void)amr_mechanism_action_step(&s_action,&next.feedback,false,now);}
    if(have_motion){
        next.submission_id=motion.action_id;
        next.submission_rc=amr_mechanism_action_submit(&s_action,&motion,&next.feedback,
            allowed && !changed,now);
    }
    /* STOP/cancel is consumed after pending motion, before any actuator output. */
    if(have_control){
        next.submission_id=control.action_id;
        next.submission_rc=amr_mechanism_action_submit(&s_action,&control,&next.feedback,allowed,now);
        if(next.submission_rc==AMR_OK && next.action.action_id!=control.action_id){
            /* New STOP/cancel needs evidence after this request, even at rest. */
            s_stop_at=now;s_zero_interval=false;
            next.feedback.stopped_confirmed=next.feedback.holding_verified=false;
        }
    }
    if(normal_pause){amr_mechanism_action_link_stop(&s_action,&next.feedback,now);}
    else if(s_velocity_enabled){
        (void)amr_mechanism_velocity_step(&s_action,&next.feedback,allowed && !changed,
            s_velocity_target,s_velocity_generation,now);
    }else{(void)amr_mechanism_action_step(&s_action,&next.feedback,allowed && !changed,now);}
    if((s_action.status.velocity_intent>0 && !up) ||
       (s_action.status.velocity_intent<0 && !down)){
        (void)amr_mechanism_action_step(&s_action,&next.feedback,false,now);
    }
    amr_mechanism_action_read(&s_action,&next.action);
    next.drive_target=0;
    if(allowed && !changed && !next.action.stop_requested){
        int64_t encoder_velocity=0;
        if(amr_mechanism_action_encoder_velocity(&s_action,&encoder_velocity)!=AMR_OK ||
           amr_mechanism_action_drive_units(&s_config.scale,encoder_velocity,
            &next.drive_target)!=AMR_OK){
            (void)amr_mechanism_action_step(&s_action,&next.feedback,false,now);
            amr_mechanism_action_read(&s_action,&next.action);
        }
    }
    /* All kernel calls above consume the original encoder sample. Publish a
     * physical sample only after output calculation, avoiding double mapping. */
    next.height_feedback_mapped=s_config.action.height_map!=NULL && next.action.homed;
    next.limit_reference_enabled=s_config.action.limit_reference_enabled;
    next.limit_stop_pending=s_action.calibrate_limit;
    next.limit_reference=s_action.reference;next.limit_edge_encoder=s_action.limit_edge_encoder;
    (void)amr_mechanism_action_physical_feedback(&s_action,&next.feedback,&next.feedback);
    next.begin_stop_check=false;
    amr_critical_enter();
    /* A disconnect during computation must not publish an old nonzero output. */
    if(!local_home && (s_session!=session || !s_online)){next.drive_target=0;}
    if(next.drive_target==0){
        if(!s_zero_interval){s_stop_at=now;next.begin_stop_check=true;}
        s_zero_interval=true;
    }else{s_zero_interval=false;}
    /* Output reports are owned by this same task between step calls. */
    if(!s_recovery_pending){next.recovery_epoch=s_recovery_epoch;}
    next.online=s_online;next.session_generation=s_session;s_status=next;
    if(out!=NULL){*out=next;}
    amr_critical_exit();
}
void amr_lift_runtime_read(lift_runtime_status_t *out)
{
    if(out==NULL){return;}amr_critical_enter();*out=s_status;amr_critical_exit();
}
void amr_lift_runtime_report_output(int32_t target, amr_rc_t rc)
{
    amr_critical_enter();
    s_status.last_submitted_target=target;s_status.last_output_rc=rc;s_status.output_attempted=true;
    if(target!=0 && rc!=AMR_OK && rc!=AMR_ERR_BUSY){s_status.output_fault=true;}
    amr_critical_exit();
}
void amr_lift_runtime_merge_state(const lift_runtime_status_t *r,state_mechanism_t *s)
{
    if(r==NULL || s==NULL){return;}
    s->lift.homed=r->action.homed;
    s->lift.position_valid=r->action.position_valid && r->feedback.position_valid;
    const int64_t mm=r->action.position/1000;
    if(mm<INT32_MIN || mm>INT32_MAX){s->lift.position_valid=false;}
    s->lift.position=s->lift.position_valid?(int32_t)mm:0;
    if(r->action.phase==MECHANISM_FAULT){
        s->lift.status_valid=true;s->lift.state=4u;
        s->lift.fault_code=(uint16_t)(0x8000u+(unsigned)r->action.reason);
    }else if(r->action.phase>=MECHANISM_HOME_CLEAR && r->action.phase<=MECHANISM_HOME_FINE){
        s->lift.status_valid=r->feedback.position_valid;s->lift.state=3u;
    }
    /* Other states retain the actual motor movement classification. */
}
