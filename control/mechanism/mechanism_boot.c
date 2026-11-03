#include "mechanism_boot.h"
#include <string.h>
void amr_mechanism_boot_init(mechanism_boot_t *c)
{if(c!=NULL){memset(c,0,sizeof(*c));c->phase=MB_WAITING;}}
static void fault(mechanism_boot_t *c,uint16_t reason)
{c->phase=MB_FAULT;c->reason=reason;c->send_lift=c->send_rotate=false;}
static void start(mechanism_boot_t *c,bool rotate,amr_time_us_t now)
{
    if(++c->request_id==0){++c->request_id;}
    c->phase=rotate?MB_HOME_ROTATE:MB_HOME_LIFT;
    c->send_rotate=rotate;c->send_lift=!rotate;c->requested_at=now;c->reason=0;
}
void amr_mechanism_boot_step(mechanism_boot_t *c,const mechanism_boot_input_t *i,amr_time_us_t now)
{
    if(c==NULL || i==NULL){return;}
    const bool connected=i->online || i->local_home_enabled;
    c->send_lift=c->send_rotate=false;
    if(i->resume_referenced && i->lift.homed && i->lift.position_valid &&
       i->rotate.homed && i->rotate.position_valid && i->lift_feedback_valid &&
       i->rotate_feedback_valid && i->lift_stopped && i->rotate_stopped &&
       i->lift_holding && i->rotate_holding){
        c->phase=MB_READY;c->waiting_reset=false;c->reason=0;
    }
    if(!c->have_epoch){c->have_epoch=true;c->recovery_epoch=i->recovery_epoch;}
    else if(i->recovery_epoch!=c->recovery_epoch){
        c->recovery_epoch=i->recovery_epoch;c->phase=MB_WAITING;c->reason=1;c->waiting_reset=false;
    }
    if(c->phase==MB_FAULT){return;}
    if(c->waiting_reset){return;}
    if(c->phase==MB_WAITING){
        c->reason=1;
        if(i->permitted && connected && i->rearmed && i->lift.phase==MECHANISM_UNHOMED &&
           i->rotate.phase==MECHANISM_UNHOMED && i->lift_feedback_valid && i->rotate_feedback_valid &&
           i->lift_stopped && i->lift_holding && i->rotate_stopped && i->rotate_holding){start(c,false,now);}
        return;
    }
    if(!i->permitted || !connected){
        if(i->link_wait || i->charging_wait){
            /* Charging is a normal pause, but cannot hide lost physical
             * references or invalid feedback in an already initialized axis. */
            if(i->charging_wait && c->phase==MB_READY){
                if(!i->lift_feedback_valid || !i->rotate_feedback_valid){fault(c,6);return;}
                if(!i->lift.homed || !i->lift.position_valid ||
                   !i->rotate.homed || !i->rotate.position_valid){fault(c,8);return;}
            }
            if(c->phase!=MB_READY){c->phase=MB_WAITING;c->reason=i->charging_wait?10:9;c->waiting_reset=true;}
            return;
        }
        fault(c,4);return;
    }
    if(!i->lift_feedback_valid || !i->rotate_feedback_valid){fault(c,6);return;}
    if(c->phase==MB_READY){
        if(!i->lift.homed || !i->lift.position_valid || !i->rotate.homed || !i->rotate.position_valid){fault(c,8);}
        return;
    }
    const bool rotate=c->phase==MB_HOME_ROTATE;
    const mechanism_action_status_t *axis=rotate?&i->rotate:&i->lift;
    const uint32_t submission=rotate?i->rotate_submission:i->lift_submission;
    const amr_rc_t rc=rotate?i->rotate_submission_rc:i->lift_submission_rc;
    if((submission==c->request_id && rc!=AMR_OK) || axis->phase==MECHANISM_FAULT ||
       axis->result==MECHANISM_FAILED || axis->result==MECHANISM_CANCELED ||
       amr_time_diff(now,c->requested_at)>=120000000u){fault(c,rotate?3:2);return;}
    if(axis->action_id!=c->request_id || axis->result!=MECHANISM_SUCCEEDED ||
       !axis->homed || !axis->position_valid || axis->phase!=MECHANISM_IDLE){return;}
    if(rotate){
        if(i->lift.homed && i->lift.position_valid && i->lift_stopped && i->lift_holding &&
           i->rotate_stopped && i->rotate_holding){c->phase=MB_READY;c->reason=0;}
    }else if(i->lift_stopped && i->lift_holding && i->rotate_stopped && i->rotate_holding){start(c,true,now);}
}
