#include "rotate_action.h"
#include <string.h>

/* Continuous velocity no longer returns to a bounded position goal. The old
 * 1e12 microdegree bound expired after 2.78h at 100 deg/s. Keep ample int64
 * arithmetic headroom while admitting the runtime's bounded unwrapped count. */
#define BOUND INT64_C(1000000000000000)
static int64_t mag(int64_t v) { return v < 0 ? -v : v; }
static bool duration(uint32_t v) { return v > 0u && v < 0x80000000u; }
int64_t amr_rotate_wrap(int64_t a)
{ a %= AMR_ROTATE_TURN; return a < 0 ? a + AMR_ROTATE_TURN : a; }
amr_rc_t amr_rotate_route(int64_t current, int64_t command,
    int64_t tolerance, int64_t *delta)
{
    if(delta == NULL || command < -359000000LL || command > 359000000LL ||
       tolerance < 0 || tolerance >= AMR_ROTATE_TURN / 2){return AMR_ERR_PARAM;}
    const int64_t ccw = amr_rotate_wrap(amr_rotate_wrap(command) - amr_rotate_wrap(current));
    const int64_t cw = ccw == 0 ? 0 : ccw - AMR_ROTATE_TURN;
    if(ccw <= tolerance || mag(cw) <= tolerance){*delta=0;}
    else if(command > 0){*delta=ccw;}
    else if(command < 0){*delta=cw;}
    else{*delta=ccw <= AMR_ROTATE_TURN / 2 ? ccw : cw;}
    return AMR_OK;
}
static bool config_ok(const rotate_action_config_t *p)
{
    return p != NULL && p->calibrated && p->max_speed > 0 && p->max_speed <= 180000000 &&
        p->acceleration > 0 && p->acceleration <= 1000000000 &&
        p->deceleration > 0 && p->deceleration <= 1000000000 &&
        p->scan_speed > 0 && p->scan_speed <= p->max_speed &&
        p->exit_speed > 0 && p->exit_speed <= p->max_speed &&
        p->exit_clearance > 0 && p->exit_clearance < p->exit_max &&
        p->window_min > 0 && p->window_min < p->window_max &&
        p->window_max < AMR_ROTATE_TURN && p->search_max >= AMR_ROTATE_TURN &&
        p->search_max < 2 * AMR_ROTATE_TURN && p->exit_max > 0 &&
        p->exit_max < AMR_ROTATE_TURN && p->position_tolerance > 0 &&
        p->position_tolerance <= 3000000 && p->stop_window > 0 &&
        p->stop_window <= p->position_tolerance && p->minimum_progress > 0 &&
        p->reverse_tolerance > 0 && p->max_feedback_speed >= p->max_speed &&
        p->max_feedback_speed <= 1000000000 && duration(p->feedback_ttl_us) &&
        duration(p->settle_us) && duration(p->stop_timeout_us) &&
        duration(p->progress_window_us) && duration(p->startup_grace_us);
}
static bool fresh(const rotate_action_t *c,const mechanism_action_feedback_t *f,amr_time_us_t n)
{
    return f != NULL && f->boot_generation == c->status.boot_generation &&
        f->position_valid && f->zero_sensor_valid && amr_time_reached(n,f->sampled_at) &&
        amr_time_diff(n,f->sampled_at) < c->config.feedback_ttl_us &&
        f->position > -BOUND && f->position < BOUND &&
        f->velocity >= -1000000000 && f->velocity <= 1000000000;
}
static bool active(const rotate_action_t *c)
{ return c->status.result == MECHANISM_ACCEPTED; }
static void enter(rotate_action_t *c,mechanism_phase_t phase,
    const mechanism_action_feedback_t *f,amr_time_us_t n)
{
    c->status.phase=phase;c->phase_at=n;c->phase_position=f?f->position:0;
    c->progress_started=false;c->stable=false;c->clear_seen=false;
}
static void stop(rotate_action_t *c,mechanism_phase_t next,mechanism_result_t result,
    mechanism_reason_t reason,const mechanism_action_feedback_t *f,amr_time_us_t n)
{
    c->after_stop=next;c->after_result=result;c->status.reason=reason;
    c->status.velocity_intent=0;c->status.stop_requested=true;
    enter(c,MECHANISM_STOPPING,f,n);
}
static void fail(rotate_action_t *c,mechanism_reason_t reason,
    const mechanism_action_feedback_t *f,amr_time_us_t n)
{
    c->status.homed=false;c->status.position_valid=false;
    if(c->status.phase!=MECHANISM_STOPPING){stop(c,MECHANISM_FAULT,MECHANISM_FAILED,reason,f,n);}
    else{c->after_stop=MECHANISM_FAULT;c->after_result=MECHANISM_FAILED;c->status.reason=reason;}
    c->status.velocity_intent=0;c->status.stop_requested=true;
}
amr_rc_t amr_rotate_action_init(rotate_action_t *c,const rotate_action_config_t *p,
    uint32_t boot,amr_time_us_t n)
{
    if(c==NULL){return AMR_ERR_PARAM;}memset(c,0,sizeof(*c));
    c->status.boot_generation=boot;c->status.phase=MECHANISM_UNHOMED;
    c->status.stop_requested=true;c->last_step=n;c->have_step=true;
    if(p!=NULL){c->config=*p;}c->configured=boot!=0 && config_ok(p);
    return c->configured?AMR_OK:AMR_ERR_PARAM;
}
amr_rc_t amr_rotate_action_submit(rotate_action_t *c,const mechanism_action_request_t *r,
    const mechanism_action_feedback_t *f,bool allowed,amr_time_us_t n)
{
    if(c==NULL || r==NULL || r->action_id==0 || r->boot_generation!=c->status.boot_generation ||
       (unsigned)r->op>MECHANISM_CANCEL || !duration(r->timeout_us) ||
       !amr_time_reached(n,r->accepted_at) || amr_time_diff(n,r->accepted_at)>=r->timeout_us){return AMR_ERR_PARAM;}
    if(c->have_request && r->action_id==c->request.action_id){
        const mechanism_action_request_t *a=&c->request;
        return a->op==r->op && a->target==r->target && a->speed_limit==r->speed_limit &&
            a->accepted_at==r->accepted_at && a->timeout_us==r->timeout_us &&
            a->cancel_action_id==r->cancel_action_id?AMR_OK:AMR_ERR_PARAM;
    }
    if(r->op==MECHANISM_CANCEL || r->op==MECHANISM_STOP){
        if(c->status.phase==MECHANISM_FAULT ||
           (c->status.phase==MECHANISM_STOPPING && c->after_result==MECHANISM_FAILED)){return AMR_ERR_STATE;}
        if(r->op==MECHANISM_CANCEL && (!active(c) || r->cancel_action_id!=c->status.action_id)){return AMR_ERR_STATE;}
        c->status.interrupted_action_id=c->status.action_id;
        c->status.interrupted_result=MECHANISM_NONE;
        c->request=*r;c->have_request=true;c->status.action_id=r->action_id;
        c->status.result=MECHANISM_ACCEPTED;
        if(c->homing){c->status.homed=false;c->status.position_valid=false;}
        stop(c,c->status.homed?MECHANISM_IDLE:MECHANISM_UNHOMED,
            MECHANISM_CANCELED,MECHANISM_REASON_NONE,f,n);return AMR_OK;
    }
    if(active(c) || c->status.phase==MECHANISM_FAULT || c->status.phase==MECHANISM_STOPPING){return AMR_ERR_BUSY;}
    if(!c->configured || !allowed || !fresh(c,f,n) || f->faults!=0 ||
       !f->stopped_confirmed || !f->holding_verified){return AMR_ERR_NOT_READY;}
    if(r->speed_limit<=0 || r->speed_limit>c->config.max_speed){return AMR_ERR_RANGE;}
    int64_t delta=0;
    if(r->op==MECHANISM_POSITION){
        if(!c->status.homed){return AMR_ERR_NOT_READY;}
        if(amr_rotate_route(f->position-c->origin,r->target,c->config.position_tolerance,&delta)!=AMR_OK){return AMR_ERR_RANGE;}
    }else if(r->target!=0){return AMR_ERR_RANGE;}
    c->request=*r;c->have_request=true;c->homing=r->op==MECHANISM_HOME;
    c->status.action_id=r->action_id;c->status.result=MECHANISM_ACCEPTED;
    c->status.reason=MECHANISM_REASON_NONE;c->status.interrupted_action_id=0;
    c->status.interrupted_result=MECHANISM_NONE;c->status.stop_requested=false;
    c->status.velocity_intent=0;c->status.target=r->target;
    c->absolute_target=f->position+delta;
    if(c->homing){
        c->status.homed=false;c->status.position_valid=false;
        c->have_entry=c->have_exit=false;
        enter(c,f->zero_active?MECHANISM_HOME_CLEAR:MECHANISM_HOME_SEEK,f,n);
    }else{enter(c,MECHANISM_MOVING,f,n);}
    return AMR_OK;
}
static int64_t sqrt_i(int64_t n)
{
    int64_t lo=0,hi=1000000001;
    while(lo+1<hi){const int64_t mid=(lo+hi)/2;if(mid<=n/mid){lo=mid;}else{hi=mid;}}
    return lo;
}
static int64_t approach(const rotate_action_t *c,int64_t distance,int64_t limit)
{
    const int64_t brake=sqrt_i(2*c->config.deceleration*mag(distance));
    const int64_t v=brake<limit?brake:limit;return distance<0?-v:v;
}
static bool guard(rotate_action_t *c,const mechanism_action_feedback_t *f,
    int64_t intended,amr_time_us_t n)
{
    if(mag(f->velocity)>c->config.max_feedback_speed){fail(c,MECHANISM_REASON_OVERSPEED,f,n);return false;}
    const int32_t dir=intended>0?1:intended<0?-1:0;
    if(dir==0){c->progress_started=false;return true;}
    if(!c->progress_started || dir!=c->progress_direction){
        c->progress_started=true;c->progress_direction=dir;c->progress_at=n;
        c->progress_anchor=c->progress_peak=f->position;return true;
    }
    if((f->position-c->progress_peak)*dir < -c->config.reverse_tolerance){fail(c,MECHANISM_REASON_REVERSE,f,n);return false;}
    if((f->position-c->progress_peak)*dir>0){c->progress_peak=f->position;}
    if(amr_time_diff(n,c->phase_at)<c->config.startup_grace_us){
        c->progress_at=n;c->progress_anchor=f->position;return true;
    }
    if(amr_time_diff(n,c->progress_at)>=c->config.progress_window_us){
        if((f->position-c->progress_anchor)*dir<c->config.minimum_progress){fail(c,MECHANISM_REASON_NO_PROGRESS,f,n);return false;}
        c->progress_at=n;c->progress_anchor=f->position;
    }
    return true;
}
void amr_rotate_action_step(rotate_action_t *c,const mechanism_action_feedback_t *f,
    bool allowed,amr_time_us_t n)
{
    if(c==NULL){return;}
    const uint32_t dt=amr_time_diff(n,c->last_step);
    const bool gap=c->have_step && (!amr_time_reached(n,c->last_step) || dt>=c->config.feedback_ttl_us);
    c->last_step=n;c->have_step=true;
    const bool valid=fresh(c,f,n);
    if(valid && c->status.homed){c->status.position=f->position-c->origin;c->status.position_valid=true;}
    else if(!valid){c->status.position_valid=false;}
    if(!allowed || !valid || gap || (f!=NULL && f->faults!=0)){
        c->status.homed=false;c->status.position_valid=false;
        if(active(c)){
            fail(c,!allowed?MECHANISM_REASON_SAFETY:
                f!=NULL && f->faults!=0?MECHANISM_REASON_DEVICE:MECHANISM_REASON_FEEDBACK,f,n);
        }
    }
    if(!active(c)){c->status.velocity_intent=0;c->status.stop_requested=true;return;}
    if(c->status.phase!=MECHANISM_STOPPING && amr_time_diff(n,c->request.accepted_at)>=c->request.timeout_us){
        fail(c,MECHANISM_REASON_TIMEOUT,f,n);
    }
    if(c->status.phase==MECHANISM_STOPPING){
        c->status.velocity_intent=0;c->status.stop_requested=true;
        if(valid && f->stopped_confirmed && f->holding_verified){
            if(!c->stable){c->stable=true;c->stable_at=f->sampled_at;}
            if(amr_time_diff(f->sampled_at,c->stable_at)>=c->config.settle_us){
                if(c->after_stop==MECHANISM_HOME_SEEK){enter(c,MECHANISM_HOME_SEEK,f,n);c->status.stop_requested=false;}
                else if(c->after_stop==MECHANISM_HOME_BACKOFF){enter(c,MECHANISM_HOME_BACKOFF,f,n);c->status.stop_requested=false;}
                else{
                    if(c->after_result==MECHANISM_SUCCEEDED){
                        if(c->homing && !f->zero_active){fail(c,MECHANISM_REASON_HOME_REPEATABILITY,f,n);return;}
                        if(mag(f->position-c->absolute_target)>c->config.position_tolerance){fail(c,MECHANISM_REASON_RANGE,f,n);return;}
                        if(c->homing){c->origin=c->center_encoder;c->status.homed=true;}
                    }
                    c->status.phase=c->after_stop;c->status.result=c->after_result;
                    c->status.interrupted_result=c->after_result;
                    c->status.position_valid=c->status.homed;
                    c->status.position=c->status.homed?f->position-c->origin:0;
                }
            }
        }else{c->stable=false;}
        if(c->status.phase==MECHANISM_STOPPING && amr_time_diff(n,c->phase_at)>=c->config.stop_timeout_us){
            c->status.phase=MECHANISM_FAULT;c->status.result=MECHANISM_FAILED;
            c->status.interrupted_result=MECHANISM_FAILED;c->status.reason=MECHANISM_REASON_STOP_TIMEOUT;
            c->status.homed=c->status.position_valid=false;
        }
        return;
    }
    if(!valid || !allowed){return;}
    const rotate_action_config_t *p=&c->config;
    int64_t desired=0,limit=c->request.speed_limit;
    if(c->status.phase==MECHANISM_HOME_CLEAR){
        if(mag(f->position-c->phase_position)>p->exit_max){fail(c,MECHANISM_REASON_TRAVEL,f,n);return;}
        if(!f->zero_active && !c->clear_seen){c->clear_seen=true;c->clear_position=f->position;}
        if(f->zero_active){c->clear_seen=false;}
        if(c->clear_seen && c->clear_position-f->position>=p->exit_clearance){
            stop(c,MECHANISM_HOME_SEEK,MECHANISM_ACCEPTED,MECHANISM_REASON_NONE,f,n);return;
        }
        desired=-(limit<p->exit_speed?limit:p->exit_speed);
    }else if(c->status.phase==MECHANISM_HOME_SEEK){
        if(f->position-c->phase_position>p->search_max){fail(c,MECHANISM_REASON_TRAVEL,f,n);return;}
        if(f->zero_active){
            c->entry_encoder=f->position;c->have_entry=true;enter(c,MECHANISM_HOME_FINE,f,n);
        }
        desired=limit<p->scan_speed?limit:p->scan_speed;
    }else if(c->status.phase==MECHANISM_HOME_FINE){
        const int64_t width=f->position-c->entry_encoder;
        if(width<0 || width>p->window_max){fail(c,MECHANISM_REASON_TRAVEL,f,n);return;}
        if(!f->zero_active){
            if(width<p->window_min){fail(c,MECHANISM_REASON_HOME_REPEATABILITY,f,n);return;}
            c->exit_encoder=f->position;c->have_exit=true;c->center_encoder=c->entry_encoder+width/2;
            c->absolute_target=c->center_encoder;
            stop(c,MECHANISM_HOME_BACKOFF,MECHANISM_ACCEPTED,MECHANISM_REASON_NONE,f,n);return;
        }
        desired=limit<p->scan_speed?limit:p->scan_speed;
    }else if(c->status.phase==MECHANISM_HOME_BACKOFF || c->status.phase==MECHANISM_MOVING){
        const int64_t error=c->absolute_target-f->position;
        if(mag(error)>2*AMR_ROTATE_TURN){fail(c,MECHANISM_REASON_TRAVEL,f,n);return;}
        if(mag(error)<=p->stop_window){
            stop(c,MECHANISM_IDLE,MECHANISM_SUCCEEDED,MECHANISM_REASON_NONE,f,n);return;
        }
        /* Ordinary positioning may not silently reverse the selected route. */
        if(c->status.phase==MECHANISM_MOVING &&
           ((c->absolute_target>c->phase_position && error<0) ||
            (c->absolute_target<c->phase_position && error>0))){
            if(mag(error)<=p->position_tolerance){stop(c,MECHANISM_IDLE,MECHANISM_SUCCEEDED,MECHANISM_REASON_NONE,f,n);}
            else{fail(c,MECHANISM_REASON_RANGE,f,n);}return;
        }
        if(c->status.phase==MECHANISM_HOME_BACKOFF && limit>p->scan_speed){limit=p->scan_speed;}
        desired=approach(c,error,limit);
    }
    if(!guard(c,f,desired,n)){return;}
    const int64_t old=c->status.velocity_intent;
    const int64_t rate=mag(desired)<mag(old)?p->deceleration:p->acceleration;
    const int64_t step=rate*dt/1000000;
    c->status.velocity_intent=desired>old?(desired-old>step?old+step:desired):
        (old-desired>step?old-step:desired);
    c->status.stop_requested=false;
}
void amr_rotate_action_link_stop(rotate_action_t *c,
    const mechanism_action_feedback_t *f,amr_time_us_t n)
{
    if(c==NULL){return;}
    if(!c->status.homed){amr_rotate_action_step(c,f,false,n);return;}
    if(c->status.phase==MECHANISM_MOVING || c->status.velocity_intent!=0){
        c->velocity_mode=false;c->homing=false;c->status.result=MECHANISM_ACCEPTED;
        stop(c,MECHANISM_IDLE,MECHANISM_CANCELED,MECHANISM_REASON_NONE,f,n);
    }
    if(c->status.phase==MECHANISM_STOPPING && c->after_stop!=MECHANISM_FAULT){
        c->after_stop=MECHANISM_IDLE;c->after_result=MECHANISM_CANCELED;c->homing=false;
    }
    amr_rotate_action_step(c,f,true,n);
    c->status.velocity_intent=0;c->status.stop_requested=true;
}
void amr_rotate_velocity_step(rotate_action_t *c,const mechanism_action_feedback_t *f,
    bool allowed,int64_t desired,amr_time_us_t n)
{
    if(c==NULL){return;}
    const int64_t old=c->velocity_mode?c->status.velocity_intent:0;
    const uint32_t dt=amr_time_diff(n,c->last_step);
    const bool was_velocity=c->velocity_mode;c->velocity_mode=false;
    amr_rotate_action_step(c,f,allowed,n);
    if(was_velocity && !c->status.homed && c->status.phase==MECHANISM_IDLE){
        c->status.result=MECHANISM_ACCEPTED;
        fail(c,!allowed?MECHANISM_REASON_SAFETY:f!=NULL && f->faults!=0?
            MECHANISM_REASON_DEVICE:MECHANISM_REASON_FEEDBACK,f,n);return;
    }
    if(c->status.phase!=MECHANISM_IDLE || !c->status.homed || !allowed){return;}
    if(desired < -c->config.max_speed || desired>c->config.max_speed){
        c->status.result=MECHANISM_ACCEPTED;fail(c,MECHANISM_REASON_RANGE,f,n);return;
    }
    if(!was_velocity){c->phase_at=n;c->progress_started=false;}
    const int64_t minimum=c->config.minimum_progress;
    const int64_t low_speed_progress=mag(old)*c->config.progress_window_us/4000000;
    if(old!=0 && low_speed_progress<minimum){c->config.minimum_progress=low_speed_progress>0?low_speed_progress:1;}
    const mechanism_result_t previous_result=c->status.result;
    c->status.result=MECHANISM_ACCEPTED; /* STOPPING must retain its proof/deadline */
    const bool progress_ok=guard(c,f,old,n);c->config.minimum_progress=minimum;
    if(!progress_ok){return;}
    c->status.result=previous_result;
    if(desired==0 || (old<0 && desired>0) || (old>0 && desired<0)){
        if(old!=0){
            c->homing=false;c->status.result=MECHANISM_ACCEPTED;
            /* Velocity STOP has no position target or tolerance. */
            stop(c,MECHANISM_IDLE,MECHANISM_CANCELED,MECHANISM_REASON_NONE,f,n);
        }
        c->progress_started=false;return;
    }
    if(old==0 && (!f->stopped_confirmed || !f->holding_verified)){return;}
    const int64_t rate=mag(desired)<mag(old)?c->config.deceleration:c->config.acceleration;
    const int64_t step=rate*dt/1000000;
    c->status.velocity_intent=desired>old?(desired-old>step?old+step:desired):
        (old-desired>step?old-step:desired);
    c->status.stop_requested=c->status.velocity_intent==0;c->velocity_mode=true;
}
