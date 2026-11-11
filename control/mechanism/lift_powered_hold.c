#include "lift_powered_hold.h"
#include <string.h>
static bool duration(uint32_t v){return v>0u && v<0x80000000u;}
static bool fresh(amr_time_us_t now,amr_time_us_t stamp,uint32_t ttl)
{return amr_time_reached(now,stamp) && amr_time_diff(now,stamp)<ttl;}
static bool after(amr_time_us_t stamp,amr_time_us_t edge)
{return (int32_t)(stamp-edge)>0;}
amr_rc_t amr_lift_powered_hold_init(lift_powered_hold_t *c,
    const lift_powered_hold_config_t *p)
{
    if(c==NULL){return AMR_ERR_PARAM;}
    memset(c,0,sizeof(*c));
    if(p==NULL || !duration(p->feedback_ttl_us) || !duration(p->status_ttl_us) ||
       !duration(p->settle_us) || p->max_position_span_counts<0){return AMR_ERR_PARAM;}
    c->config=*p;c->configured=true;return AMR_OK;
}
void amr_lift_powered_hold_step_with_speed_limit(lift_powered_hold_t *c,
    const amr_motor_status_t *m,uint32_t boot,amr_time_us_t stop_at,
    amr_time_us_t now,int32_t max_abs_raw_speed,lift_powered_hold_status_t *out)
{
    if(c==NULL){if(out!=NULL){memset(out,0,sizeof(*out));}return;}
    const bool gap=c->have_step && (!amr_time_reached(now,c->last_step) ||
        amr_time_diff(now,c->last_step)>=c->config.feedback_ttl_us);
    const bool changed=!c->have_step || boot!=c->status.boot_generation || stop_at!=c->stop_at;
    if(gap || changed){
        c->stable=false;c->causal_matured=false;c->settled=false;
        /* A resumed observer first needs new samples. A new stop retains
         * strict ordering against its supplied edge, including future edges. */
        c->causal_at=changed?stop_at:now;
    }
    /* Once the boundary is older than the entire allowed sample age, every
     * fresh input necessarily follows it. Latch that fact for this interval:
     * signed subtraction against an ancient edge fails after 2^31 us. */
    if(!c->causal_matured && amr_time_reached(now,c->causal_at) &&
       amr_time_diff(now,c->causal_at)>=c->config.feedback_ttl_us){c->causal_matured=true;}
    c->have_step=true;c->last_step=now;c->stop_at=stop_at;
    c->status.boot_generation=boot;c->status.observed=false;c->status.inputs_valid=false;
    const bool valid=c->configured && boot!=0u && m!=NULL &&
        m->online && m->state==AMR_MOTOR_ST_READY && m->faults==0u &&
        m->sw_seen && m->mode_actual==3 && (m->status_word&0x006fu)==0x0027u &&
        fresh(now,m->last_sw,c->config.status_ttl_us) &&
        fresh(now,m->last_alive,AMR_MOTOR_ALIVE_TIMEOUT_US) && m->fb_seen &&
        fresh(now,m->last_fb,c->config.feedback_ttl_us) &&
        m->target_cmd_seen && fresh(now,m->last_target_cmd,c->config.feedback_ttl_us) &&
        (c->causal_matured ||
         (after(m->last_fb,c->causal_at) && after(m->last_target_cmd,c->causal_at))) &&
        m->target_cmd==0 && max_abs_raw_speed>=0 &&
        m->velocity>=-max_abs_raw_speed && m->velocity<=max_abs_raw_speed;
    if(!valid){c->stable=false;c->settled=false;goto done;}
    c->status.inputs_valid=true;c->status.stamp=m->last_fb;
    if(c->stable && !amr_time_reached(m->last_fb,c->last_feedback)){c->stable=false;c->settled=false;}
    if(!c->stable){
        c->stable=true;c->settled=false;c->status.stable_since=m->last_fb;
        c->status.position_min=c->status.position_max=m->position_inc;
    }else{
        if(m->position_inc<c->status.position_min){c->status.position_min=m->position_inc;}
        if(m->position_inc>c->status.position_max){c->status.position_max=m->position_inc;}
        if((int64_t)c->status.position_max-c->status.position_min>c->config.max_position_span_counts){
            /* Drift invalidates this interval; a new stable interval starts here. */
            c->settled=false;c->status.stable_since=m->last_fb;
            c->status.position_min=c->status.position_max=m->position_inc;
        }
    }
    c->last_feedback=m->last_fb;
    /* Repeated reads of one sample cannot mature the observation. */
    c->settled=c->settled || amr_time_diff(m->last_fb,c->status.stable_since)>=c->config.settle_us;
    c->status.observed=c->settled;
done:
    if(out!=NULL){*out=c->status;}
}

void amr_lift_powered_hold_step(lift_powered_hold_t *c,
    const amr_motor_status_t *m,uint32_t boot,amr_time_us_t stop_at,
    amr_time_us_t now,lift_powered_hold_status_t *out)
{
    amr_lift_powered_hold_step_with_speed_limit(c,m,boot,stop_at,now,0,out);
}
