#include "mechanism_action.h"
#include <string.h>
#include <limits.h>
#define POSITION_BOUND INT64_C(1000000000000)
#define RATE_BOUND INT64_C(1000000000)
static int64_t magnitude(int64_t v){return v<0?-v:v;}
static bool duration(uint32_t v){return v>0u && v<0x80000000u;}
static bool config_ok(const mechanism_action_config_t *p)
{
    if(p->limit_reference_enabled && (p->height_map==NULL || !amr_lift_height_map_valid(p->height_map) ||
       p->minimum!=0 || p->zero_offset!=0 || p->maximum!=p->height_map->points[p->height_map->count-1].height_um ||
       p->overtravel_margin<=0 || p->overtravel_margin>p->maximum/2)){return false;}
    if(p->height_map!=NULL && (!amr_lift_height_map_valid(p->height_map) ||
       p->minimum!=0 || p->zero_offset!=0 ||
       p->maximum>p->height_map->points[p->height_map->count-1].height_um)){return false;}
    return p->calibrated && p->home_active_edge && p->minimum>=-POSITION_BOUND &&
        p->maximum<=POSITION_BOUND && p->minimum<p->maximum &&
        p->zero_offset>=p->minimum && p->zero_offset<=p->maximum &&
        p->max_speed>0 && p->max_speed<=RATE_BOUND && p->acceleration>0 &&
        p->acceleration<=RATE_BOUND && p->deceleration>0 && p->deceleration<=RATE_BOUND &&
        p->home_fast_speed>0 && p->home_fast_speed<=p->max_speed &&
        p->home_fine_speed>0 && p->home_fine_speed<=p->home_fast_speed &&
        p->home_exit_speed>0 && p->home_exit_speed<=p->max_speed &&
        p->home_max_travel>0 && p->home_max_travel<=POSITION_BOUND &&
        p->home_exit_max_travel>0 && p->home_exit_max_travel<=p->home_max_travel &&
        p->home_fine_max_travel>0 && p->home_fine_max_travel<=p->home_max_travel &&
        p->position_tolerance>0 && p->position_tolerance<(p->maximum-p->minimum)/2 &&
        p->position_stop_window>0 && p->position_stop_window<=p->position_tolerance &&
        p->home_tolerance>0 && p->home_tolerance<=p->position_tolerance &&
        p->standstill_speed>0 && p->standstill_speed<=p->max_speed &&
        duration(p->feedback_ttl_us) && duration(p->home_stage_timeout_us) &&
        duration(p->home_exit_timeout_us) && duration(p->home_fine_timeout_us) &&
        duration(p->stop_timeout_us) && duration(p->debounce_us) && duration(p->settle_us) &&
        p->home_exit_clearance>=0 && p->home_exit_clearance<p->home_exit_max_travel &&
        (!p->motion_guard_enabled || (p->motion_min_speed>0 && p->motion_min_speed<=p->home_fine_speed &&
         p->minimum_progress>0 && p->minimum_progress<=p->home_fine_max_travel &&
         p->reverse_tolerance>0 && p->reverse_tolerance<=p->home_fine_max_travel &&
         p->max_feedback_speed>=p->max_speed && p->max_feedback_speed<=RATE_BOUND &&
         duration(p->startup_grace_us) && duration(p->progress_window_us)));
}
static bool feedback_ok(const mechanism_action_t *c,const mechanism_action_feedback_t *f,amr_time_us_t now)
{
    return f!=NULL && f->boot_generation==c->status.boot_generation &&
        f->position_valid && f->zero_sensor_valid && f->lower_valid && f->upper_valid &&
        duration(c->config.feedback_ttl_us) && amr_time_reached(now,f->sampled_at) &&
        amr_time_diff(now,f->sampled_at)<c->config.feedback_ttl_us &&
        f->position>=-POSITION_BOUND && f->position<=POSITION_BOUND &&
        f->velocity>=-RATE_BOUND && f->velocity<=RATE_BOUND;
}
static bool active(const mechanism_action_t *c)
{return c->status.phase>=MECHANISM_HOME_CLEAR && c->status.phase<=MECHANISM_FAULT;}
static void enter(mechanism_action_t *c,mechanism_phase_t phase,
    const mechanism_action_feedback_t *f,amr_time_us_t now)
{
    c->status.phase=phase;c->phase_at=now;c->phase_position=f?f->position:0;
    c->stable=false;c->sensor_clear_stable=false;c->ramp_remainder=0;
    c->progress_started=false;
}
static void stop_for(mechanism_action_t *c,mechanism_phase_t next,mechanism_result_t result,
    mechanism_reason_t reason,const mechanism_action_feedback_t *f,amr_time_us_t now)
{
    c->after_stop=next;c->after_result=result;c->status.reason=reason;
    c->status.velocity_intent=0;c->status.stop_requested=true;
    enter(c,MECHANISM_STOPPING,f,now);
}
static void fail(mechanism_action_t *c,mechanism_reason_t reason,
    const mechanism_action_feedback_t *f,amr_time_us_t now)
{
    c->status.homed=false;c->status.position_valid=false;c->establish_origin=false;
    c->calibrate_limit=false;amr_lift_reference_reset(&c->reference);
    if(c->status.phase!=MECHANISM_STOPPING && c->status.phase!=MECHANISM_FAULT){
        stop_for(c,MECHANISM_FAULT,MECHANISM_FAILED,reason,f,now);
    }else{c->after_stop=MECHANISM_FAULT;c->after_result=MECHANISM_FAILED;c->status.reason=reason;}
    c->status.velocity_intent=0;c->status.stop_requested=true;
}
static bool identical(const mechanism_action_request_t *a,const mechanism_action_request_t *b)
{
    return a->op==b->op && a->action_id==b->action_id && a->boot_generation==b->boot_generation &&
        a->cancel_action_id==b->cancel_action_id && a->target==b->target &&
        a->speed_limit==b->speed_limit && a->accepted_at==b->accepted_at && a->timeout_us==b->timeout_us;
}
amr_rc_t amr_mechanism_action_init(mechanism_action_t *c,mechanism_axis_t axis,
    const mechanism_action_config_t *p,uint32_t boot,amr_time_us_t now)
{
    if(c==NULL){return AMR_ERR_PARAM;}
    memset(c,0,sizeof(*c));c->status.phase=MECHANISM_UNHOMED;c->status.stop_requested=true;
    c->status.boot_generation=boot;c->axis=axis;c->last_step=now;c->have_step=true;
    if(p==NULL || boot==0u || axis!=MECHANISM_LIFT){return AMR_ERR_PARAM;}
    c->config=*p;c->config_valid=config_ok(p);
    return c->config_valid?AMR_OK:AMR_ERR_PARAM;
}
amr_rc_t amr_mechanism_action_submit(mechanism_action_t *c,
    const mechanism_action_request_t *r,const mechanism_action_feedback_t *f,bool allowed,amr_time_us_t now)
{
    if(c==NULL){return AMR_ERR_PARAM;}
    if(r==NULL || (unsigned)r->op>(unsigned)MECHANISM_CANCEL || r->action_id==0u ||
       r->boot_generation!=c->status.boot_generation || c->status.boot_generation==0u){
        fail(c,MECHANISM_REASON_TIME,f,now);return AMR_ERR_PARAM;
    }
    if(c->have_request && r->action_id==c->request.action_id){
        if(identical(r,&c->request)){return AMR_OK;}
        fail(c,MECHANISM_REASON_CONFIG,f,now);return AMR_ERR_PARAM;
    }
    if(!duration(r->timeout_us) || !amr_time_reached(now,r->accepted_at) ||
       amr_time_diff(now,r->accepted_at)>=r->timeout_us){
        fail(c,MECHANISM_REASON_TIME,f,now);return AMR_ERR_PARAM;
    }
    if(r->op==MECHANISM_HOME || r->op==MECHANISM_POSITION){
        if(active(c)){return AMR_ERR_BUSY;}
        if(!c->config_valid){return AMR_ERR_PARAM;}
        if(!allowed || !feedback_ok(c,f,now) || f->faults ||
            (f->lower_active && f->upper_active) || !f->holding_verified || !f->stopped_confirmed){return AMR_ERR_NOT_READY;}
        if(r->speed_limit<=0 || r->speed_limit>c->config.max_speed){return AMR_ERR_RANGE;}
        if(c->config.motion_guard_enabled && r->speed_limit<c->config.motion_min_speed){return AMR_ERR_RANGE;}
        if(r->op==MECHANISM_POSITION && (!c->status.homed || r->target<c->config.minimum || r->target>c->config.maximum)){
            return AMR_ERR_STATE;
        }
    }else if(r->op==MECHANISM_CANCEL){
        if(!active(c) || r->cancel_action_id!=c->status.action_id ||
            c->status.phase==MECHANISM_FAULT){return AMR_ERR_STATE;}
    }
    if((r->op==MECHANISM_STOP || r->op==MECHANISM_CANCEL) && active(c)){
        c->status.interrupted_action_id=c->status.action_id;
        c->status.interrupted_result=MECHANISM_ACCEPTED;
    }else{c->status.interrupted_action_id=0;c->status.interrupted_result=MECHANISM_NONE;}
    c->request=*r;c->have_request=true;c->status.action_id=r->action_id;
    c->status.result=MECHANISM_ACCEPTED;c->status.reason=MECHANISM_REASON_NONE;
    c->status.target=r->target;c->status.velocity_intent=0;c->status.stop_requested=true;
    if(r->op==MECHANISM_STOP || r->op==MECHANISM_CANCEL){
        if(!c->status.homed){c->status.position_valid=false;}
        c->establish_origin=false;
        c->calibrate_limit=false;
        stop_for(c,c->status.homed?MECHANISM_IDLE:MECHANISM_UNHOMED,
            r->op==MECHANISM_CANCEL?MECHANISM_CANCELED:MECHANISM_SUCCEEDED,MECHANISM_REASON_NONE,f,now);
    }else if(r->op==MECHANISM_HOME){
        c->status.homed=false;c->status.position_valid=false;c->establish_origin=false;
        c->calibrate_limit=false;amr_lift_reference_reset(&c->reference);
        enter(c,f->zero_active?MECHANISM_HOME_CLEAR:MECHANISM_HOME_SEEK,f,now);
    }else{enter(c,MECHANISM_MOVING,f,now);}
    return AMR_OK;
}
static int64_t braking_speed(int64_t limit,int64_t distance,int64_t deceleration)
{
    int64_t lo=0,hi=limit;
    while(lo<hi){
        const int64_t mid=lo+(hi-lo+1)/2;
        if(mid*mid/(2*deceleration)<=distance){lo=mid;}else{hi=mid-1;}
    }
    return lo;
}
static void ramp(mechanism_action_t *c,int64_t desired,uint32_t dt)
{
    const int64_t old=c->status.velocity_intent;
    const bool reversing=(old<0 && desired>0) || (old>0 && desired<0);
    if(reversing){desired=0;}
    const int64_t a=(magnitude(desired)<magnitude(old))?c->config.deceleration:c->config.acceleration;
    const int64_t numerator=a*dt+c->ramp_remainder;
    const int64_t change=numerator/1000000;c->ramp_remainder=numerator%1000000;
    if(desired>old){c->status.velocity_intent=(desired-old<=change)?desired:old+change;}
    else{c->status.velocity_intent=(old-desired<=change)?desired:old-change;}
    c->status.stop_requested=c->status.velocity_intent==0;
}
static bool motion_progress(mechanism_action_t *c,const mechanism_action_feedback_t *f,amr_time_us_t now)
{
    if(!c->config.motion_guard_enabled){return true;}
    if(magnitude(f->velocity)>c->config.max_feedback_speed){
        fail(c,MECHANISM_REASON_OVERSPEED,f,now);return false;
    }
    const int32_t sign=c->status.velocity_intent>0?1:c->status.velocity_intent<0?-1:0;
    if(sign==0){return true;}
    const int64_t position=f->position*sign;
    if(!c->progress_started || sign!=c->progress_direction){
        c->progress_started=true;c->progress_direction=sign;c->progress_at=now;
        c->progress_anchor=c->progress_peak=position;return true;
    }
    if(position>c->progress_peak){c->progress_peak=position;}
    if(c->progress_peak-position>c->config.reverse_tolerance){
        fail(c,MECHANISM_REASON_REVERSE,f,now);return false;
    }
    const uint32_t age=amr_time_diff(now,c->progress_at);
    const uint32_t window=c->config.progress_window_us;
    if(c->config.limit_reference_enabled){
        /* Sliding RAW encoder progress watchdog. Fresh PDOs, nonzero reported
         * velocity or a coordinate re-anchor cannot conceal a frozen encoder. */
        if(position-c->progress_anchor>=c->config.minimum_progress){
            c->progress_at=now;c->progress_anchor=position;return true;
        }
        if(age>=window && amr_time_diff(now,c->phase_at)>=c->config.startup_grace_us){
            fail(c,MECHANISM_REASON_NO_PROGRESS,f,now);return false;
        }
        return true;
    }
    if(age>=window && amr_time_diff(now,c->phase_at)>=c->config.startup_grace_us){
        if(position-c->progress_anchor<c->config.minimum_progress){
            fail(c,MECHANISM_REASON_NO_PROGRESS,f,now);return false;
        }
        c->progress_at=now;c->progress_anchor=position;
    }
    return true;
}
amr_rc_t amr_mechanism_action_physical_feedback(const mechanism_action_t *c,
    const mechanism_action_feedback_t *encoder,mechanism_action_feedback_t *physical)
{
    if(c==NULL || encoder==NULL || physical==NULL){return AMR_ERR_PARAM;}
    *physical=*encoder;
    if(c->config.height_map==NULL){return AMR_OK;}
    amr_rc_t rc;
    if(c->status.homed){
        if(c->config.limit_reference_enabled){
            int64_t height,velocity;
            rc=amr_lift_reference_project(c->config.height_map,&c->reference,
                encoder->position,encoder->velocity,c->config.overtravel_margin,&height,&velocity);
            if(rc==AMR_OK){physical->position=c->origin+height;physical->velocity=velocity;}
            else{physical->position_valid=false;}
            return rc;
        }
        /* Origin stays in encoder coordinates and is re-established by HOME.
         * Keep the absolute offset so the kernel's relative subtraction works. */
        const int64_t delta=encoder->position-c->origin;
        int64_t height;
        rc=amr_lift_height_forward(c->config.height_map,delta,&height);
        if(rc==AMR_OK){
            physical->position=c->origin+height;
            rc=amr_lift_height_velocity(c->config.height_map,delta,encoder->velocity,&physical->velocity);
        }
    }else{
        /* Before HOME, travel/edge checks use encoder coordinates. Velocity
         * protection uses the worst calibrated gain without inventing height. */
        rc=amr_lift_height_unhomed_velocity(c->config.height_map,encoder->velocity,&physical->velocity);
    }
    if(rc!=AMR_OK){physical->position_valid=false;}
    return rc;
}
amr_rc_t amr_mechanism_action_encoder_velocity(const mechanism_action_t *c,int64_t *velocity)
{
    if(c==NULL || velocity==NULL){return AMR_ERR_PARAM;}
    *velocity=0;
    if(c->status.stop_requested){return AMR_OK;}
    if(c->config.height_map==NULL){*velocity=c->status.velocity_intent;return AMR_OK;}
    if(c->config.limit_reference_enabled && c->status.homed){
        if(c->velocity_mode){
            return amr_lift_reference_velocity_at(c->config.height_map,&c->reference,
                c->velocity_encoder_position,c->status.velocity_intent,c->config.feedback_ttl_us,velocity);
        }
        return amr_lift_reference_output(c->config.height_map,&c->reference,c->status.velocity_intent,velocity);
    }
    return amr_lift_height_safe_output(c->config.height_map,c->status.velocity_intent,velocity);
}
static bool endpoint_stop(mechanism_action_t *c,const mechanism_action_feedback_t *raw,
    const mechanism_action_feedback_t *f,amr_time_us_t now)
{
    if(!c->config.limit_reference_enabled || !c->status.homed || c->status.phase!=MECHANISM_MOVING){return false;}
    if((f->lower_active && magnitude(c->status.position-c->config.minimum)>c->config.overtravel_margin) ||
       (f->upper_active && magnitude(c->status.position-c->config.maximum)>c->config.overtravel_margin)){
        fail(c,MECHANISM_REASON_LIMIT,f,now);return true;
    }
    const int direction=c->request.target==c->config.maximum?1:c->request.target==c->config.minimum?-1:
        c->request.target>c->status.position?1:c->request.target<c->status.position?-1:0;
    if(!((direction>0 && f->upper_active) || (direction<0 && f->lower_active))){return false;}
    const int64_t endpoint=direction>0?c->config.maximum:c->config.minimum;
    if(magnitude(c->status.position-endpoint)>c->config.overtravel_margin ||
       magnitude(c->request.target-endpoint)>c->config.position_tolerance){
        fail(c,MECHANISM_REASON_LIMIT,f,now);return true;
    }
    /* Immediate zero at the expected switch. Calibration waits for fresh
     * stopped/holding evidence, and a still-active unambiguous switch. */
    c->calibrate_limit=true;c->calibration_upper=direction>0;c->limit_edge_encoder=raw->position;
    stop_for(c,MECHANISM_IDLE,MECHANISM_SUCCEEDED,MECHANISM_REASON_NONE,f,now);
    return true;
}
amr_rc_t amr_mechanism_action_step(mechanism_action_t *c,
    const mechanism_action_feedback_t *f,bool allowed,amr_time_us_t now)
{
    if(c==NULL){return AMR_ERR_PARAM;}
    const uint32_t dt=amr_time_diff(now,c->last_step);
    if(c->have_step && !amr_time_reached(now,c->last_step)){
        fail(c,MECHANISM_REASON_TIME,f,now);return AMR_ERR_STATE;
    }
    c->last_step=now;c->have_step=true;
    const bool fresh=feedback_ok(c,f,now);
    if(!fresh){
        if(active(c) || c->status.homed){fail(c,MECHANISM_REASON_FEEDBACK,f,now);}
        /* A lost source must not suspend the independent stopping deadline.
         * Keep zero and wait for stop evidence; never report success here. */
        if(c->status.phase==MECHANISM_STOPPING && duration(c->config.stop_timeout_us) &&
           amr_time_diff(now,c->phase_at)>=c->config.stop_timeout_us){
            c->after_stop=MECHANISM_FAULT;c->after_result=MECHANISM_FAILED;
            c->status.reason=MECHANISM_REASON_STOP_TIMEOUT;c->establish_origin=false;
        }
        c->status.velocity_intent=0;c->status.stop_requested=true;return AMR_ERR_NOT_READY;
    }
    const mechanism_action_feedback_t raw=*f;
    if(c->config.limit_reference_enabled && (!allowed || f->faults || (f->lower_active && f->upper_active)) &&
       (active(c) || c->status.homed)){
        fail(c,f->faults?MECHANISM_REASON_DEVICE:!allowed?MECHANISM_REASON_SAFETY:MECHANISM_REASON_LIMIT,f,now);
    }
    mechanism_action_feedback_t physical;
    if(amr_mechanism_action_physical_feedback(c,f,&physical)!=AMR_OK){
        fail(c,MECHANISM_REASON_RANGE,f,now);return AMR_ERR_RANGE;
    }
    f=&physical;
    if(c->status.homed){
        c->status.position=f->position-c->origin;c->status.position_valid=true;
        const int64_t margin=c->config.limit_reference_enabled?c->config.overtravel_margin:c->config.home_tolerance;
        if(c->status.position<c->config.minimum-margin ||
           c->status.position>c->config.maximum+margin){
            fail(c,MECHANISM_REASON_RANGE,f,now);
        }
    }
    if(!allowed || f->faults || (f->lower_active && f->upper_active)){
        if(active(c) || c->status.homed){
            fail(c,f->faults?MECHANISM_REASON_DEVICE:!allowed?MECHANISM_REASON_SAFETY:MECHANISM_REASON_LIMIT,f,now);
        }
    }
    if(c->config.limit_reference_enabled && c->status.phase==MECHANISM_MOVING){
        if(dt>c->config.feedback_ttl_us){fail(c,MECHANISM_REASON_TIME,f,now);}
        else if(amr_time_diff(now,c->request.accepted_at)>=c->request.timeout_us){
            fail(c,MECHANISM_REASON_TIMEOUT,f,now);
        }else if(c->config.motion_guard_enabled && magnitude(f->velocity)>c->config.max_feedback_speed){
            fail(c,MECHANISM_REASON_OVERSPEED,f,now);
        }
    }
    if(endpoint_stop(c,&raw,f,now)){return AMR_OK;}
    if(c->status.phase==MECHANISM_STOPPING || c->status.phase==MECHANISM_FAULT){
        c->status.velocity_intent=0;c->status.stop_requested=true;
        if(duration(c->config.stop_timeout_us) && amr_time_diff(now,c->phase_at)>=c->config.stop_timeout_us){
            c->after_stop=MECHANISM_FAULT;c->after_result=MECHANISM_FAILED;c->status.reason=MECHANISM_REASON_STOP_TIMEOUT;
            c->status.homed=false;c->status.position_valid=false;
            c->establish_origin=false;
            c->calibrate_limit=false;amr_lift_reference_reset(&c->reference);
        }
        const bool stopped=f->stopped_confirmed && f->holding_verified &&
            magnitude(f->velocity)<=c->config.standstill_speed && duration(c->config.settle_us);
        if(!stopped){c->stable=false;return AMR_OK;}
        if(!c->stable){c->stable=true;c->stable_at=now;}
        if(amr_time_diff(now,c->stable_at)<c->config.settle_us){return AMR_OK;}
        if(c->calibrate_limit){
            const bool hit=c->calibration_upper?f->upper_active:f->lower_active;
            if(!hit || amr_lift_reference_anchor(c->config.height_map,&c->reference,
                c->calibration_upper,raw.position,c->config.overtravel_margin)!=AMR_OK){
                fail(c,hit?MECHANISM_REASON_RANGE:MECHANISM_REASON_LIMIT,f,now);return AMR_ERR_STATE;
            }
            c->origin=c->reference.lower_encoder;
            c->status.position=c->calibration_upper?c->config.maximum:c->config.minimum;
            c->status.homed=c->status.position_valid=true;c->calibrate_limit=false;
        }
        if(c->establish_origin){
            if(!f->zero_active || magnitude(f->position-c->home_edge_position)>c->config.home_tolerance){
                c->establish_origin=false;c->status.reason=MECHANISM_REASON_HOME_REPEATABILITY;
                c->after_stop=MECHANISM_FAULT;c->after_result=MECHANISM_FAILED;
            }else{
                if(c->config.limit_reference_enabled){
                    amr_lift_reference_reset(&c->reference);
                    if(amr_lift_reference_anchor(c->config.height_map,&c->reference,false,
                        raw.position,c->config.overtravel_margin)!=AMR_OK){
                        fail(c,MECHANISM_REASON_RANGE,f,now);return AMR_ERR_STATE;
                    }
                    c->origin=c->reference.lower_encoder;c->status.homed=true;
                    c->status.position=0;c->status.position_valid=true;c->establish_origin=false;
                }else{
                c->origin=c->home_edge_position-c->config.zero_offset;c->status.homed=true;
                c->status.position=f->position-c->origin;c->status.position_valid=true;c->establish_origin=false;
                if(c->config.height_map!=NULL &&
                   (amr_lift_height_forward(c->config.height_map,c->status.position,&c->status.position)!=AMR_OK ||
                    magnitude(c->status.position)>c->config.home_tolerance)){
                    c->status.homed=false;c->status.position_valid=false;
                    c->status.reason=MECHANISM_REASON_HOME_REPEATABILITY;
                    c->after_stop=MECHANISM_FAULT;c->after_result=MECHANISM_FAILED;
                }
                }
            }
        }
        if(c->request.op==MECHANISM_POSITION && c->after_result==MECHANISM_SUCCEEDED &&
            magnitude(c->request.target-c->status.position)>c->config.position_tolerance){
            c->after_stop=MECHANISM_FAULT;c->after_result=MECHANISM_FAILED;
            c->status.reason=MECHANISM_REASON_RANGE;
            c->status.homed=false;c->status.position_valid=false;
        }
        const mechanism_phase_t next=c->after_stop;
        if(c->status.interrupted_action_id!=0u){
            c->status.interrupted_result=c->after_result==MECHANISM_FAILED?MECHANISM_FAILED:MECHANISM_CANCELED;
        }
        c->status.result=c->after_result;enter(c,next,f,now);
        return AMR_OK;
    }
    if(c->status.phase==MECHANISM_IDLE || c->status.phase==MECHANISM_UNHOMED){
        c->status.velocity_intent=0;c->status.stop_requested=true;return AMR_OK;
    }
    if(dt>c->config.feedback_ttl_us){fail(c,MECHANISM_REASON_TIME,f,now);return AMR_ERR_STATE;}
    if(amr_time_diff(now,c->request.accepted_at)>=c->request.timeout_us){
        fail(c,MECHANISM_REASON_TIMEOUT,f,now);return AMR_ERR_TIMEOUT;
    }
    mechanism_action_feedback_t progress=*f;
    if(c->config.limit_reference_enabled){progress.position=raw.position;}
    if(!motion_progress(c,&progress,now)){return AMR_ERR_STATE;}
    int64_t desired=0;
    if(c->status.phase==MECHANISM_MOVING){
        const int64_t margin=c->config.limit_reference_enabled?c->config.overtravel_margin:c->config.home_tolerance;
        if(c->status.position<c->config.minimum-margin ||
           c->status.position>c->config.maximum+margin){
            fail(c,MECHANISM_REASON_RANGE,f,now);return AMR_ERR_RANGE;
        }
        const int64_t error=c->request.target-c->status.position;
        const bool endpoint=c->config.limit_reference_enabled &&
            (c->request.target==c->config.minimum || c->request.target==c->config.maximum);
        if(!endpoint && magnitude(error)<=c->config.position_stop_window){
            stop_for(c,MECHANISM_IDLE,MECHANISM_SUCCEEDED,MECHANISM_REASON_NONE,f,now);return AMR_OK;
        }
        if(endpoint){
            const int sign=c->request.target==c->config.maximum?1:-1;
            const int64_t distance=error*sign>0?error*sign:0;
            desired=braking_speed(c->request.speed_limit,distance,c->config.deceleration);
            if(desired<c->config.home_fine_speed){desired=c->config.home_fine_speed;}
            if(desired>c->request.speed_limit){desired=c->request.speed_limit;}
            desired*=sign;
        }else{
            desired=braking_speed(c->request.speed_limit,magnitude(error),c->config.deceleration);
            if(error<0){desired=-desired;}
        }
    }else{
        const bool leaving=c->status.phase==MECHANISM_HOME_CLEAR || c->status.phase==MECHANISM_HOME_BACKOFF;
        const bool fine=c->status.phase==MECHANISM_HOME_FINE;
        const uint32_t phase_timeout=leaving?c->config.home_exit_timeout_us:
            fine?c->config.home_fine_timeout_us:c->config.home_stage_timeout_us;
        const int64_t phase_travel=leaving?c->config.home_exit_max_travel:
            fine?c->config.home_fine_max_travel:c->config.home_max_travel;
        if(amr_time_diff(now,c->phase_at)>=phase_timeout ||
           magnitude(f->position-c->phase_position)>phase_travel){
            fail(c,MECHANISM_REASON_TRAVEL,f,now);return AMR_ERR_TIMEOUT;
        }
        if(leaving){
            if(!f->zero_active){
                if(!c->sensor_clear_stable){c->sensor_clear_stable=true;c->clear_at=now;c->clear_position=f->position;}
                if(amr_time_diff(now,c->clear_at)>=c->config.debounce_us &&
                   f->position-c->clear_position>=c->config.home_exit_clearance){
                    stop_for(c,c->status.phase==MECHANISM_HOME_CLEAR?MECHANISM_HOME_SEEK:MECHANISM_HOME_FINE,
                        MECHANISM_ACCEPTED,MECHANISM_REASON_NONE,f,now);return AMR_OK;
                }
            }else{c->sensor_clear_stable=false;}
            desired=c->config.home_exit_speed;
        }else if(f->zero_active){
            if(c->status.phase==MECHANISM_HOME_FINE){
                c->home_edge_position=f->position;c->establish_origin=true;
                stop_for(c,MECHANISM_IDLE,MECHANISM_SUCCEEDED,MECHANISM_REASON_NONE,f,now);
            }else{stop_for(c,MECHANISM_HOME_BACKOFF,MECHANISM_ACCEPTED,MECHANISM_REASON_NONE,f,now);}
            return AMR_OK;
        }else{desired=-(c->status.phase==MECHANISM_HOME_FINE?c->config.home_fine_speed:c->config.home_fast_speed);}
        if(magnitude(desired)>c->request.speed_limit){desired=desired<0?-c->request.speed_limit:c->request.speed_limit;}
    }
    if(((desired<0 || c->status.velocity_intent<0) && f->lower_active) ||
       ((desired>0 || c->status.velocity_intent>0) && f->upper_active)){
        fail(c,MECHANISM_REASON_LIMIT,f,now);return AMR_ERR_STATE;
    }
    ramp(c,desired,dt);return AMR_OK;
}
void amr_mechanism_action_read(const mechanism_action_t *c,mechanism_action_status_t *out)
{if(c!=NULL && out!=NULL){*out=c->status;}}
void amr_mechanism_action_link_stop(mechanism_action_t *c,
    const mechanism_action_feedback_t *f,amr_time_us_t now)
{
    if(c==NULL){return;}
    if(!c->status.homed){(void)amr_mechanism_action_step(c,f,false,now);return;}
    if(c->status.phase==MECHANISM_MOVING || c->status.velocity_intent!=0){
        c->velocity_mode=false;c->establish_origin=false;c->calibrate_limit=false;
        c->status.result=MECHANISM_ACCEPTED;
        stop_for(c,MECHANISM_IDLE,MECHANISM_CANCELED,MECHANISM_REASON_NONE,f,now);
    }
    if(c->status.phase==MECHANISM_STOPPING && c->after_stop!=MECHANISM_FAULT){
        c->after_stop=MECHANISM_IDLE;c->after_result=MECHANISM_CANCELED;
        c->calibrate_limit=false;c->establish_origin=false;
    }
    (void)amr_mechanism_action_step(c,f,true,now);
    c->status.velocity_intent=0;c->status.stop_requested=true;
}
amr_rc_t amr_mechanism_velocity_step(mechanism_action_t *c,
    const mechanism_action_feedback_t *f,bool allowed,int64_t desired,uint32_t generation,amr_time_us_t now)
{
    if(c==NULL){return AMR_ERR_PARAM;}
    const int64_t old=c->velocity_mode?c->status.velocity_intent:0;
    const uint32_t dt=amr_time_diff(now,c->last_step);
    const bool was_velocity=c->velocity_mode;
    c->velocity_mode=false;
    const amr_rc_t rc=amr_mechanism_action_step(c,f,allowed,now);
    if(rc!=AMR_OK || c->status.phase!=MECHANISM_IDLE || !c->status.homed || !allowed){return rc;}
    if(dt>=c->config.feedback_ttl_us){fail(c,MECHANISM_REASON_TIME,f,now);return AMR_ERR_TIMEOUT;}
    if(desired < -c->config.max_speed || desired>c->config.max_speed){
        fail(c,MECHANISM_REASON_RANGE,f,now);return AMR_ERR_RANGE;
    }
    if(generation!=c->velocity_command_generation){
        c->velocity_command_generation=generation;c->velocity_blocked_direction=0;
    }
    const int dir=desired>0?1:desired<0?-1:0;
    if(dir==c->velocity_blocked_direction){desired=0;}
    mechanism_action_feedback_t physical;
    if(amr_mechanism_action_physical_feedback(c,f,&physical)!=AMR_OK){return AMR_ERR_RANGE;}
    c->velocity_encoder_position=f->position;
    c->status.velocity_intent=old;
    if(!was_velocity){c->phase_at=now;c->progress_started=false;}
    /* Speed guard uses actual physical speed, raw encoder progress cannot be
     * concealed by an endpoint coordinate correction. */
    mechanism_action_feedback_t progress=physical;progress.position=f->position;
    const int64_t minimum=c->config.minimum_progress;
    const int64_t low_speed_progress=magnitude(old)*c->config.progress_window_us/4000000;
    if(old!=0 && low_speed_progress<minimum){c->config.minimum_progress=low_speed_progress>0?low_speed_progress:1;}
    const bool progress_ok=motion_progress(c,&progress,now);c->config.minimum_progress=minimum;
    if(!progress_ok){return AMR_ERR_FAULT;}
    if((dir>0 && f->upper_active) || (dir<0 && f->lower_active)){
        c->velocity_blocked_direction=dir;
        if(c->config.limit_reference_enabled){
            c->request.target=dir>0?c->config.maximum:c->config.minimum;
            c->status.phase=MECHANISM_MOVING;
            if(endpoint_stop(c,f,&physical,now)){return AMR_OK;}
            c->status.phase=MECHANISM_IDLE;
        }
        desired=0;
    }
    if(desired==0 || (old<0 && desired>0) || (old>0 && desired<0)){
        c->status.velocity_intent=0;c->status.stop_requested=true;
        if(old!=0){stop_for(c,MECHANISM_IDLE,MECHANISM_SUCCEEDED,MECHANISM_REASON_NONE,&physical,now);}
        c->progress_started=false;return AMR_OK;
    }
    if(old==0 && (!f->stopped_confirmed || !f->holding_verified)){return AMR_ERR_NOT_READY;}
    c->velocity_mode=true;ramp(c,desired,dt);return AMR_OK;
}
static bool scale_ok(const mechanism_action_scale_t *p)
{
    return p!=NULL && p->measured && p->physical_units_per_rev>0 && p->physical_units_per_rev<=1000000 &&
        p->counts_per_rev>0 && p->velocity_units_per_rpm>0 &&
        (p->positive_drive_sign==1 || p->positive_drive_sign==-1);
}
amr_rc_t amr_mechanism_action_feedback_units(const mechanism_action_scale_t *p,
    int32_t raw_position,int32_t raw_velocity,int64_t *position,int64_t *velocity)
{
    if(position!=NULL){*position=0;}if(velocity!=NULL){*velocity=0;}
    if(!scale_ok(p) || position==NULL || velocity==NULL){return AMR_ERR_PARAM;}
    *position=(int64_t)raw_position*p->physical_units_per_rev*p->positive_drive_sign/p->counts_per_rev;
    *velocity=(int64_t)raw_velocity*p->physical_units_per_rev*p->positive_drive_sign/
        ((int64_t)60*p->velocity_units_per_rpm);
    return AMR_OK;
}
amr_rc_t amr_mechanism_action_drive_units(const mechanism_action_scale_t *p,
    int64_t velocity,int32_t *drive)
{
    if(drive!=NULL){*drive=0;}
    if(!scale_ok(p) || drive==NULL || velocity < -RATE_BOUND || velocity>RATE_BOUND){return AMR_ERR_PARAM;}
    int64_t value=magnitude(velocity);
    if(value>INT64_MAX/60){return AMR_ERR_RANGE;}
    value*=60;
    if(value>INT64_MAX/p->velocity_units_per_rpm){return AMR_ERR_RANGE;}
    value=value*p->velocity_units_per_rpm/p->physical_units_per_rev;
    if(velocity<0){value=-value;}
    value*=p->positive_drive_sign;
    if(value>INT32_MAX || value<INT32_MIN){return AMR_ERR_RANGE;}
    *drive=(int32_t)value;return AMR_OK;
}
