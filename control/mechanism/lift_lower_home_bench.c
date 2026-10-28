#include "lift_lower_home_bench.h"
#include <string.h>
#define SEEK_MAX_COUNTS 1039290 /* historical estimate 85mm */
#define SEEK_MIN_COUNTS 733612 /* early lower switch: fail at <~60mm */
#define EXIT_CLEAR_COUNTS 6113 /* historical estimate 0.5mm after release */
#define FINE_MAX_COUNTS 48907 /* historical estimate 4mm */
static int32_t delta(int32_t a,int32_t b)
{return (int32_t)((uint32_t)a-(uint32_t)b);}
static bool after(amr_time_us_t a,amr_time_us_t b){return (int32_t)(a-b)>0;}
static bool good(const lift_jog_feedback_t *f)
{return f!=NULL && f->device_ok && f->feedback_fresh && f->target_fresh;}
static void stop(lift_lower_home_bench_t *h,lift_jog_reason_t reason,amr_time_us_t now)
{
    lift_jog_bench_t *c=&h->common;c->target=0;c->ready=false;
    if(c->reason==LJ_NONE){c->reason=reason;}
    if(c->phase!=LJ_STOPPING){
        c->phase=LJ_STOPPING;c->stop_at=now;c->begin_stop=true;
        c->have_stop_stability=false;c->stopped_confirmed=false;
    }
}
static void moving(lift_lower_home_bench_t *h,lift_home_stage_t stage,
    const lift_jog_feedback_t *f,amr_time_us_t now)
{
    lift_jog_bench_t *c=&h->common;h->stage=stage;h->stage_at=now;h->stage_position=f->position;
    h->watch_at=now;h->watch_position=f->position;
    c->phase=LJ_MOVING;c->target=0;c->submitted=false;c->stopped_confirmed=false;
}
void amr_lift_lower_home_init(lift_lower_home_bench_t *h,uint32_t cookie,amr_time_us_t now)
{memset(h,0,sizeof(*h));amr_lift_jog_init(&h->common,cookie,now);h->stage=LHB_SEEK;}
void amr_lift_lower_repeat_init(lift_lower_home_bench_t *h,uint32_t cookie,amr_time_us_t now)
{amr_lift_lower_home_init(h,cookie,now);h->repeat_lower=true;h->stage=LHB_BACKOFF;}
void amr_lift_lower_home_report(lift_lower_home_bench_t *h,int32_t target,amr_rc_t rc,amr_time_us_t now)
{
    lift_jog_bench_t *c=&h->common;c->last_submitted=target;c->output_rc=rc;
    if(rc==AMR_OK){c->submitted=true;c->last_submit_at=now;}
    if(c->phase==LJ_MOVING && ((target==0 && !h->stage_pending) || (rc!=AMR_OK && rc!=AMR_ERR_BUSY))){
        stop(h,target==0?LJ_SAFETY:LJ_OUTPUT,now);
    }
}
void amr_lift_lower_home_step(lift_lower_home_bench_t *h,const lift_jog_feedback_t *f,
    const lift_jog_request_t *r,amr_time_us_t now)
{
    lift_jog_bench_t *c=&h->common;c->begin_stop=false;c->target=0;
    if(c->phase==LJ_DONE || c->phase==LJ_FAULT){return;}
    if(h->stage_pending){h->stage_pending=false;c->submitted=false;}
    const bool healthy=good(f) && f->agent && f->safety_ok;
    if(c->phase==LJ_IDLE){
        const bool start_sensor=h->repeat_lower?(!f->upper && f->lower && f->up_allowed):
            (f->upper && !f->lower && f->down_allowed);
        const bool stable=healthy && start_sensor &&
            f->velocity==0 && f->target==0 && after(f->feedback_at,c->initialized_at) &&
            after(f->target_at,c->initialized_at);
        if(!stable){c->have_idle_stability=c->ready=false;}
        else if(!c->have_idle_stability){c->have_idle_stability=true;c->idle_stable_at=now;}
        else{c->ready=amr_time_diff(now,c->idle_stable_at)>=200000u;}
    }
    if(r!=NULL && r->sequence!=0 && (int32_t)(r->sequence-c->last_sequence)>0){
        c->last_sequence=r->sequence;
        const bool fresh=r->cookie==c->cookie && amr_time_reached(now,r->stamp) &&
            amr_time_diff(now,r->stamp)<150000u;
        if(!fresh){if(c->attempted){stop(h,LJ_PROTOCOL,now);}}
        else if(r->operation==1u && c->phase==LJ_IDLE && !c->attempted){
            c->attempted=true;
            if(!c->ready){c->phase=LJ_FAULT;c->reason=LJ_GATE;return;}
            c->ready=false;c->start_position=f->position;c->started_at=c->heartbeat_at=now;
            if(h->repeat_lower){
                /* Initial stopped position is a bound reference, not a newly
                 * measured trigger edge. Only fine_edges[] count as repeats. */
                h->first_edge=f->position;h->first_edge_seen=true;
                moving(h,LHB_BACKOFF,f,now);
            }else{moving(h,LHB_SEEK,f,now);}
        }else if(r->operation==2u && c->attempted){c->heartbeat_at=now;}
        else if(r->operation==3u && c->attempted){stop(h,LJ_USER_STOP,now);}
    }
    if(c->attempted){
        if(!good(f)){stop(h,LJ_FEEDBACK,now);}
        else if(!f->agent){stop(h,LJ_AGENT,now);}
        else if(!f->safety_ok || (f->upper && f->lower)){stop(h,LJ_SAFETY,now);}
        else if(amr_time_diff(now,c->heartbeat_at)>=300000u){stop(h,LJ_TTL,now);}
        else if(amr_time_diff(now,c->started_at)>=(h->repeat_lower?60000000u:120000000u)){stop(h,LJ_NO_PROGRESS,now);}
    }
    if(c->phase==LJ_MOVING){
        const bool backoff=h->stage==LHB_BACKOFF;
        const int32_t sign=backoff?-1:1;
        const int64_t progress=(int64_t)sign*delta(f->position,h->stage_position);
        const int64_t velocity=(int64_t)sign*f->velocity;
        const uint32_t elapsed=amr_time_diff(now,h->stage_at);
        const int32_t speed=h->stage==LHB_SEEK?LIFT_JOG_RAW_TARGET:-LIFT_JOG_RETURN_RAW_TARGET;
        const int32_t max_travel=h->stage==LHB_SEEK?SEEK_MAX_COUNTS:
            (backoff?LIFT_JOG_MAX_COUNTS:FINE_MAX_COUNTS);
        const uint32_t max_time=h->stage==LHB_SEEK?90000000u:(backoff?5000000u:8000000u);
        if(progress>max_travel){stop(h,LJ_TRAVEL,now);}
        else if(progress < -LIFT_JOG_HOLD_WINDOW || velocity < -19563){stop(h,LJ_REVERSE,now);}
        else if(velocity>2*speed){stop(h,LJ_SPEED,now);}
        else if(h->stage!=LHB_SEEK && f->upper){stop(h,LJ_SAFETY,now);}
        else if(h->stage==LHB_SEEK && f->upper && progress>LIFT_JOG_MAX_COUNTS){stop(h,LJ_SAFETY,now);}
        else if(!backoff && f->lower){
            if(h->stage==LHB_SEEK){
                h->first_edge=f->position;h->first_edge_seen=true;
                stop(h,progress<SEEK_MIN_COUNTS?LJ_TRAVEL:LJ_NONE,now);
            }else{
                h->fine_edge=f->position;h->fine_edge_seen=true;
                if(h->cycle_count<3u){h->fine_edges[h->cycle_count]=f->position;}
                const int64_t difference=delta(h->fine_edge,h->first_edge);
                stop(h,progress<500 || difference < -EXIT_CLEAR_COUNTS || difference>EXIT_CLEAR_COUNTS?
                    LJ_TRAVEL:LJ_NONE,now);
            }
        }else if(backoff && !f->lower && !h->exit_edge_seen){
            h->exit_edge_seen=true;h->exit_edge=f->position;
        }
        if(c->phase==LJ_MOVING){
            if(backoff && h->exit_edge_seen && -(int64_t)delta(f->position,h->exit_edge)>=EXIT_CLEAR_COUNTS){
                stop(h,LJ_NONE,now);
            }else if(backoff?!f->up_allowed:!f->down_allowed){stop(h,LJ_SAFETY,now);}
            else if(elapsed>=max_time){stop(h,LJ_NO_PROGRESS,now);}
            else if(elapsed>=750000u && progress<(h->stage==LHB_SEEK?3056:1528)){stop(h,LJ_NO_PROGRESS,now);}
            else if(amr_time_diff(now,h->watch_at)>=1000000u &&
                (int64_t)sign*delta(f->position,h->watch_position)<1000){stop(h,LJ_NO_PROGRESS,now);}
            else if(elapsed>=200000u && (!c->submitted || amr_time_diff(now,c->last_submit_at)>=200000u)){
                stop(h,LJ_OUTPUT,now);
            }else{
                c->target=sign*speed;
                if(amr_time_diff(now,h->watch_at)>=1000000u){h->watch_at=now;h->watch_position=f->position;}
            }
        }
    }
    if(c->phase==LJ_STOPPING){
        const bool stopped=good(f) && f->target==0 && f->velocity==0 &&
            after(f->target_at,c->stop_at) && after(f->feedback_at,c->stop_at);
        if(!stopped){c->have_stop_stability=false;}
        else if(!c->have_stop_stability){c->have_stop_stability=true;c->stop_stable_at=now;}
        else if(amr_time_diff(now,c->stop_stable_at)>=200000u){
            c->stopped_confirmed=true;c->stop_position=f->position;
            if(c->reason!=LJ_NONE){c->phase=LJ_FAULT;}
            else{
                c->phase=LJ_HOLDING;c->hold_at=now;c->hold_min=c->hold_max=0;
                h->hold_velocity_excursion=false;
            }
        }
        if(c->phase==LJ_STOPPING && amr_time_diff(now,c->stop_at)>=2000000u){
            c->phase=LJ_FAULT;c->reason=LJ_STOP_TIMEOUT;
        }
    }
    if(c->phase==LJ_HOLDING){
        const int32_t drift=delta(f->position,c->stop_position);
        if(drift<c->hold_min){c->hold_min=drift;}if(drift>c->hold_max){c->hold_max=drift;}
        const bool expected_sensor=h->stage==LHB_BACKOFF?!f->lower:f->lower;
        const bool velocity_excess=f->velocity < -1956 || f->velocity>1956;
        if(!expected_sensor || f->target!=0 ||
            (int64_t)c->hold_max-c->hold_min>LIFT_JOG_HOLD_WINDOW){stop(h,LJ_DRIFT,now);}
        else if(velocity_excess){
            /* Only the three-repeat experiment tolerates a brief low-level
             * velocity excursion. Never count that interval as holding. */
            if(!h->repeat_lower || f->velocity < -19563 || f->velocity>19563){stop(h,LJ_DRIFT,now);}
            else{
                c->hold_at=now;
                if(!h->hold_velocity_excursion){h->hold_velocity_excursion=true;h->hold_velocity_since=now;}
                else if(amr_time_diff(now,h->hold_velocity_since)>=100000u){stop(h,LJ_DRIFT,now);}
            }
        }else if(amr_time_diff(now,c->hold_at)>=(h->stage==LHB_FINE?5000000u:1000000u)){
            h->hold_velocity_excursion=false;
            if(h->stage==LHB_FINE){
                h->cycle_count++;
                if(h->repeat_lower && h->cycle_count<3u){
                    h->exit_edge_seen=false;h->fine_edge_seen=false;
                    moving(h,LHB_BACKOFF,f,now);
                }else{c->phase=LJ_DONE;c->powered_hold_observed=true;h->stage=LHB_COMPLETE;}
            }
            else if(h->stage==LHB_SEEK){moving(h,LHB_BACKOFF,f,now);}
            else{moving(h,LHB_FINE,f,now);}
            /* Keep a zero-output barrier this tick; the next tick guards the
             * new direction. This cannot accept another START. */
            if(c->phase==LJ_MOVING){h->stage_pending=true;}
        }else{h->hold_velocity_excursion=false;}
    }
}
