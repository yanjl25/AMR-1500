#include "drive_odometry.h"
#include <string.h>
#include <stdatomic.h>
static bool fresh(amr_time_us_t now,amr_time_us_t stamp,uint32_t ttl)
{return amr_time_reached(now,stamp) && amr_time_diff(now,stamp)<ttl;}
static bool position(const amr_motor_status_t *motor,amr_time_us_t now,int32_t *value,amr_time_us_t *stamp)
{
    /* Torque enable is not a prerequisite for measuring manual wheel motion. */
    if(motor==NULL || !motor->online ||
       !fresh(now,motor->last_alive,AMR_MOTOR_ALIVE_TIMEOUT_US)){return false;}
    const bool tpdo=motor->fb_seen && fresh(now,motor->last_fb,100000u);
    const bool sdo=motor->position_sdo_seen && fresh(now,motor->last_position_sdo,100000u);
    if(!tpdo && !sdo){return false;}
    if(sdo && (!tpdo || amr_time_reached(motor->last_position_sdo,motor->last_fb))){
        *value=motor->position_sdo;*stamp=motor->last_position_sdo;
    }else{*value=motor->position_inc;*stamp=motor->last_fb;}
    return true;
}
static bool parameters(const amr_chassis_params_t *p)
{return p!=NULL && p->measured && p->wheel_radius>0 && p->track_width>0 && p->gear_num!=0u && p->gear_den!=0u;}
static bool same(const amr_chassis_params_t *a,const amr_chassis_params_t *b)
{return a->wheel_radius==b->wheel_radius && a->track_width==b->track_width &&
    a->gear_num==b->gear_num && a->gear_den==b->gear_den && a->measured==b->measured;}
void amr_drive_odom_capture(amr_drive_odometry_t *c,const amr_motor_status_t *l,
    const amr_motor_status_t *r,const amr_chassis_params_t *p,amr_time_us_t now,state_drive_odometry_t *out)
{
    if(c==NULL || out==NULL){return;}
    memset(out,0,sizeof(*out));out->sampled=true;out->stamp=now;
    int32_t positions[2]={0,0};amr_time_us_t stamps[2]={0,0};
    const bool params_ok=parameters(p);
    /* Evaluate both wheels even when one fails, to preserve evidence. */
    const bool left_ok=position(l,now,&positions[0],&stamps[0]);
    const bool right_ok=position(r,now,&positions[1],&stamps[1]);
    bool usable=params_ok && left_ok && right_ok;
    const bool was_continuous=c->initialized && c->pose.baseline && c->pose.continuous;
    const amr_time_us_t previous[2]={c->pose.stamp[0],c->pose.stamp[1]};
    bool paired=usable;
    if(usable){
        const int32_t skew=(int32_t)((uint32_t)stamps[0]-(uint32_t)stamps[1]);
        paired=skew<=30000 && skew>=-30000;
    }
    if(!usable){
        c->warming=false;
        if(c->initialized && c->pose.baseline){amr_planar_odom_break(&c->pose,6u);}
    }else if(!c->initialized){
        /* Still exclude power-on/enable dummy counts before the first origin. */
        if(l->state!=AMR_MOTOR_ST_READY || r->state!=AMR_MOTOR_ST_READY){c->warming=false;return;}
        if(!c->warming){c->warming=true;c->ready_since=now;c->first_stamp[0]=stamps[0];c->first_stamp[1]=stamps[1];}
        /* Exclude enable-time dummy positions. Origin begins after fresh READY
         * feedback on both sides has continued for 200ms, before any test pulse. */
        if(paired && amr_time_diff(now,c->ready_since)>=200000u && stamps[0]!=c->first_stamp[0] && stamps[1]!=c->first_stamp[1]){
            c->initialized=amr_planar_odom_init(&c->pose,p);
        }
    }
    if(c->initialized){
        if(usable && !same(&c->pose.params,p)){amr_planar_odom_break(&c->pose,7u);}
        if(usable && paired){
            (void)amr_planar_odom_update(&c->pose,positions,stamps);
        }
        if(c->pose.baseline && (!fresh(now,c->pose.stamp[0],100000u) || !fresh(now,c->pose.stamp[1],100000u))){
            amr_planar_odom_break(&c->pose,6u);
        }
        out->x=(int32_t)(c->pose.x_um/1000);out->y=(int32_t)(c->pose.y_um/1000);
        out->yaw=c->pose.yaw_urad/1000;out->continuous=c->pose.continuous && c->pose.baseline;
        out->left_stamp=c->pose.stamp[0];out->right_stamp=c->pose.stamp[1];
        out->updates=c->pose.updates;out->fault=c->pose.fault;
    }
    if(was_continuous && !c->pose.continuous && !c->first_fault.valid){
        amr_drive_odom_first_fault_t *f=&c->first_fault;
        f->now=now;f->fault=c->pose.fault;f->updates=c->pose.updates;
        memcpy(f->previous_stamp,previous,sizeof previous);
        memcpy(f->selected_stamp,stamps,sizeof stamps);
        if(l)f->wheel[0]=*l;
        if(r)f->wheel[1]=*r;
        if(p)f->requested_params=*p;
        f->parameters_valid=params_ok;f->paired=paired;
        f->reason_mask=(!params_ok?AMR_ODOM_DIAG_PARAMS:0u) |
            (!left_ok?AMR_ODOM_DIAG_LEFT_INPUT:0u) |
            (!right_ok?AMR_ODOM_DIAG_RIGHT_INPUT:0u) |
            (usable&&!paired?AMR_ODOM_DIAG_PAIR_SKEW:0u) |
            ((c->pose.fault==6u&&usable)?AMR_ODOM_DIAG_PAIR_EXPIRED:0u) |
            (c->pose.fault!=6u?AMR_ODOM_DIAG_INTEGRATOR:0u);
        atomic_thread_fence(memory_order_release);
        f->valid=true; /* Commit last, never refresh on subsequent bad samples. */
    }
    /* A feedback gap starts a new measured segment. Preserve the last pose,
     * discard unknown gap travel, and retain the sticky fault/first snapshot.
     * Never auto-recover configuration changes or implausible encoder jumps. */
    if(c->initialized && !c->pose.continuous && (c->pose.fault==2u || c->pose.fault==6u)){
        if(!usable || !paired || !same(&c->pose.params,p)){c->recovering=false;}
        else{
            if(!c->recovering){
                c->recovering=true;c->recovery_since=now;
                memcpy(c->recovery_stamp,stamps,sizeof stamps);
            }
            if(amr_time_diff(now,c->recovery_since)>=200000u &&
               stamps[0]!=c->recovery_stamp[0] && stamps[1]!=c->recovery_stamp[1]){
                memcpy(c->pose.position,positions,sizeof positions);
                memcpy(c->pose.stamp,stamps,sizeof stamps);
                memset(c->pose.wheel_remainder,0,sizeof c->pose.wheel_remainder);
                c->pose.center_remainder=0;c->pose.theta_remainder=0;
                c->pose.x_remainder=c->pose.y_remainder=0;
                c->pose.baseline=c->pose.continuous=true;c->recovering=false;c->recoveries++;
                out->continuous=true;out->left_stamp=stamps[0];out->right_stamp=stamps[1];
            }
        }
    }
}
bool amr_drive_odom_valid(const state_drive_odometry_t *pose,amr_time_us_t now)
{return pose!=NULL && pose->sampled && pose->continuous && fresh(now,pose->stamp,100000u) &&
    fresh(now,pose->left_stamp,100000u) && fresh(now,pose->right_stamp,100000u);}
