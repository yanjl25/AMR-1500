#include "odom_gap_bench.h"
amr_odom_gap_bench_t g_odom_gap_bench;
void amr_odom_gap_bench_input(amr_odom_gap_bench_t *b,amr_motor_status_t *l,
    amr_time_us_t now,bool safe,const state_drive_odometry_t *previous)
{
    if(b->state>=4u){return;}
    if(b->state==0u && !amr_drive_odom_valid(previous,now)){return;}
    if(!safe){b->state=5u;b->abort_code=1u;b->done_at=now;return;}
    if(b->state==0u){
        if(!amr_drive_odom_valid(previous,now)){return;}
        b->state=1u;b->baseline_at=now;
    }
    if(b->state==1u && amr_time_diff(now,b->baseline_at)>=60000000u){
        if(!amr_drive_odom_valid(previous,now)){
            b->state=5u;b->abort_code=2u;b->done_at=now;return;
        }
        b->state=2u;b->gap_at=now;
        b->before_x=previous->x;b->before_y=previous->y;b->before_yaw=previous->yaw;
        b->frozen_fb_at=l->last_fb;b->frozen_sdo_at=l->last_position_sdo;
        b->frozen_fb_position=l->position_inc;b->frozen_sdo_position=l->position_sdo;
    }
    if(b->state==2u){
        if(amr_time_diff(now,b->gap_at)>=5000000u){b->state=3u;b->resume_at=now;}
        else{
            /* Only this consumer's copy is changed; real feedback and velocity
             * producers keep running. Freeze both possible position sources. */
            l->last_fb=b->frozen_fb_at;l->last_position_sdo=b->frozen_sdo_at;
            l->position_inc=b->frozen_fb_position;l->position_sdo=b->frozen_sdo_position;
            b->gap_ticks++;
        }
    }
    if(b->state==3u){
        b->restored_ticks++;
        if(amr_time_diff(now,b->resume_at)>=10000000u){b->state=4u;b->done_at=now;}
    }
}
void amr_odom_gap_bench_observe(amr_odom_gap_bench_t *b,
    const state_drive_odometry_t *p,amr_time_us_t now)
{
    if(b->state!=2u && b->state!=3u && b->state!=4u){return;}
    if(b->state==4u && now!=b->done_at){return;}
    const bool valid=amr_drive_odom_valid(p,now);
    if(!valid && b->invalid_at==0u){b->invalid_at=now;}
    if(b->state==2u && !valid){b->invalid_gap_ticks++;}
    if(b->state>=3u && valid && (p->fault==0u ||
       amr_time_diff(now,b->resume_at)<200000u)){b->unexpected_valid_ticks++;}
    b->after_x=p->x;b->after_y=p->y;b->after_yaw=p->yaw;
    b->last_fault=p->fault;b->last_updates=p->updates;
}
