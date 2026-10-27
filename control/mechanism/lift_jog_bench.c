#include "lift_jog_bench.h"
#include <string.h>
static int32_t delta(int32_t position,int32_t origin)
{return (int32_t)((uint32_t)position-(uint32_t)origin);}
static bool after(amr_time_us_t stamp,amr_time_us_t boundary)
{return (int32_t)(stamp-boundary)>0;}
static bool good(const lift_jog_feedback_t *f)
{return f!=NULL && f->device_ok && f->feedback_fresh && f->target_fresh;}
static lift_jog_reason_t gate(const lift_jog_bench_t *c,const lift_jog_feedback_t *f)
{
    if(!good(f)){return LJ_FEEDBACK;}
    if(!f->agent){return LJ_AGENT;}
    if(!f->safety_ok || f->lower ||
       (c->return_upper ? (!f->up_allowed && !f->upper) : !f->down_allowed)){return LJ_SAFETY;}
    return LJ_NONE;
}
static void stop(lift_jog_bench_t *c,lift_jog_reason_t reason,amr_time_us_t now)
{
    c->phase=LJ_STOPPING;c->target=0;c->stop_at=now;c->begin_stop=true;
    c->have_stop_stability=false;c->ready=false;c->stopped_confirmed=false;
    if(c->reason==LJ_NONE){c->reason=reason;}
}
void amr_lift_jog_init(lift_jog_bench_t *c,uint32_t cookie,amr_time_us_t now)
{
    memset(c,0,sizeof(*c));c->cookie=cookie;c->initialized_at=now;
}
void amr_lift_jog_init_return_upper(lift_jog_bench_t *c,uint32_t cookie,amr_time_us_t now)
{amr_lift_jog_init(c,cookie,now);c->return_upper=true;}
void amr_lift_jog_report(lift_jog_bench_t *c,int32_t target,amr_rc_t rc,amr_time_us_t now)
{
    c->last_submitted=target;c->output_rc=rc;
    if(rc==AMR_OK){c->submitted=true;c->last_submit_at=now;}
    if(c->phase==LJ_MOVING && (target==0 || (rc!=AMR_OK && rc!=AMR_ERR_BUSY))){
        stop(c,target==0?LJ_SAFETY:LJ_OUTPUT,now);
    }
}
void amr_lift_jog_step(lift_jog_bench_t *c,const lift_jog_feedback_t *f,
    const lift_jog_request_t *r,amr_time_us_t now)
{
    c->begin_stop=false;c->target=0;
    if(c->phase==LJ_DONE || c->phase==LJ_FAULT){return;}
    const lift_jog_reason_t blocked=gate(c,f);
    const int32_t sign=c->return_upper?-1:1;
    if(c->phase==LJ_IDLE){
        const bool stable=blocked==LJ_NONE && (c->return_upper?!f->upper:f->upper) && !f->lower &&
            f->velocity==0 && f->target==0 &&
            after(f->feedback_at,c->initialized_at) && after(f->target_at,c->initialized_at);
        if(!stable){c->have_idle_stability=c->ready=false;}
        else if(!c->have_idle_stability){c->have_idle_stability=true;c->idle_stable_at=now;}
        else{c->ready=amr_time_diff(now,c->idle_stable_at)>=200000u;}
    }
    if(r!=NULL && r->sequence!=0u && (int32_t)(r->sequence-c->last_sequence)>0){
        c->last_sequence=r->sequence;
        const bool fresh=r->cookie==c->cookie && amr_time_reached(now,r->stamp) &&
            amr_time_diff(now,r->stamp)<150000u;
        if(!fresh){
            if(c->phase==LJ_MOVING || c->phase==LJ_HOLDING){stop(c,LJ_PROTOCOL,now);}
        }else if(r->operation==1u && c->phase==LJ_IDLE && !c->attempted){
            c->attempted=true;
            if(!c->ready){c->phase=LJ_FAULT;c->reason=LJ_GATE;return;}
            c->phase=LJ_MOVING;c->ready=false;c->start_position=f->position;
            c->started_at=c->heartbeat_at=now;c->submitted=false;
        }else if(r->operation==2u && c->phase==LJ_MOVING){c->heartbeat_at=now;}
        else if(r->operation==3u && c->phase!=LJ_IDLE){stop(c,LJ_USER_STOP,now);}
        /* A replay, duplicate START or refresh cannot restart or extend 2 s. */
    }
    if(c->phase==LJ_MOVING || c->phase==LJ_HOLDING){
        if(blocked!=LJ_NONE){stop(c,blocked,now);}
        else{
            const int64_t displacement=(int64_t)sign*delta(f->position,c->start_position);
            const int64_t velocity=(int64_t)sign*f->velocity;
            if(displacement>LIFT_JOG_MAX_COUNTS){stop(c,LJ_TRAVEL,now);}
            else if(displacement < -LIFT_JOG_HOLD_WINDOW || velocity < -19563){stop(c,LJ_REVERSE,now);}
            else if(velocity>2*(c->return_upper?-LIFT_JOG_RETURN_RAW_TARGET:LIFT_JOG_RAW_TARGET)){stop(c,LJ_SPEED,now);}
        }
    }
    if(c->phase==LJ_MOVING){
        const uint32_t elapsed=amr_time_diff(now,c->started_at);
        const int64_t progress=(int64_t)sign*delta(f->position,c->start_position);
        if(amr_time_diff(now,c->heartbeat_at)>=300000u){stop(c,LJ_TTL,now);}
        else if(c->return_upper && f->upper){stop(c,progress<500?LJ_NO_PROGRESS:LJ_NONE,now);}
        else if(elapsed>=(c->return_upper?5000000u:2000000u)){
            stop(c,c->return_upper || progress<12226?LJ_NO_PROGRESS:LJ_NONE,now);
        }
        else if(elapsed>=750000u && progress<(c->return_upper?1528:3056)){stop(c,LJ_NO_PROGRESS,now);}
        else if(elapsed>=200000u && (!c->submitted || amr_time_diff(now,c->last_submit_at)>=200000u)){
            stop(c,LJ_OUTPUT,now);
        }else{c->target=c->return_upper?LIFT_JOG_RETURN_RAW_TARGET:LIFT_JOG_RAW_TARGET;}
    }
    if(c->phase==LJ_STOPPING){
        const bool stopped=good(f) && f->target==0 && f->velocity==0 &&
            after(f->target_at,c->stop_at) && after(f->feedback_at,c->stop_at);
        if(!stopped){c->have_stop_stability=false;}
        else if(!c->have_stop_stability){c->have_stop_stability=true;c->stop_stable_at=now;}
        else if(amr_time_diff(now,c->stop_stable_at)>=200000u){
            c->stopped_confirmed=true;c->stop_position=f->position;
            if(c->reason!=LJ_NONE){c->phase=LJ_FAULT;}
            else{c->phase=LJ_HOLDING;c->hold_at=now;c->hold_min=c->hold_max=0;}
        }
        if(c->phase==LJ_STOPPING && amr_time_diff(now,c->stop_at)>=2000000u){
            c->phase=LJ_FAULT;c->reason=LJ_STOP_TIMEOUT;
        }
    }
    if(c->phase==LJ_HOLDING){
        const int32_t drift=delta(f->position,c->stop_position);
        if(drift<c->hold_min){c->hold_min=drift;}if(drift>c->hold_max){c->hold_max=drift;}
        if(!good(f) || (c->return_upper && !f->upper) || f->target!=0 || f->velocity < -1956 || f->velocity>1956 ||
           (int64_t)c->hold_max-c->hold_min>LIFT_JOG_HOLD_WINDOW){stop(c,LJ_DRIFT,now);}
        else if(amr_time_diff(now,c->hold_at)>=5000000u){
            c->phase=LJ_DONE;c->powered_hold_observed=true;
        }
    }
}
