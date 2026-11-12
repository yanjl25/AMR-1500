#include "velocity_topics.h"
#include "cmd_snapshot.h"
#include "startup_supervisor.h"
#include "safety_supervisor.h"
#include "critical.h"
#include "../../config/velocity_topic_config.h"
#include <math.h>
#include <limits.h>
#include <string.h>

typedef struct {
    amr_velocity_channel_status_t status;
    amr_time_us_t received_at;
    bool have_sample, live;
} channel_t;
static channel_t s_channels[2];
static amr_mechanism_velocity_t s_target;
static bool s_online, s_ready;
static amr_time_us_t s_ready_at;
static uint32_t s_epoch, s_sequence;
static uint16_t s_block_reason;

static void discard(void)
{
    s_target=(amr_mechanism_velocity_t){0};
    s_channels[0].live=s_channels[1].live=false;
    cmd_snapshot_invalidate();
}
void amr_velocity_topics_init(void)
{
    memset(s_channels,0,sizeof(s_channels));
    s_target=(amr_mechanism_velocity_t){0};s_online=s_ready=false;
    s_ready_at=0;s_sequence=0;s_epoch=amr_startup_action_epoch();
    s_block_reason=VT_REJECT_NOT_READY;
}
void amr_velocity_topics_set_online(bool online)
{
    amr_critical_enter();
    if(!online || s_online!=online){discard();s_ready=false;s_block_reason=VT_REJECT_NOT_READY;}
    s_online=online;amr_critical_exit();
}
void amr_velocity_topics_ready(bool ready,amr_velocity_reject_t reason,amr_time_us_t now)
{
    amr_critical_enter();
    const uint32_t epoch=amr_startup_action_epoch();
    if(!ready || epoch!=s_epoch){discard();}
    if(ready && !amr_startup_permitted(SS_P_LIFT_POSITION|SS_P_ROTATE_POSITION,now)){
        /* Charging can leave chassis reception ready. Retire mechanism goals
         * immediately so a short unplug cannot replay a pre-charge speed. */
        s_target=(amr_mechanism_velocity_t){0};s_channels[1].live=false;
    }
    s_epoch=epoch;s_ready=ready;s_ready_at=now;
    s_block_reason=reason==VT_REJECT_HOME || reason==VT_REJECT_RECOVERY?(uint16_t)reason:VT_REJECT_NOT_READY;
    amr_critical_exit();
}
static uint16_t permission(amr_time_us_t now,uint32_t permits)
{
    if(!s_online){return VT_REJECT_OFFLINE;}
    if(!amr_safety_bms_motion_allowed() || amr_safety_faults()!=0){return VT_REJECT_SAFETY;}
    if(!s_ready || amr_time_diff(now,s_ready_at)>=AMR_STARTUP_TTL_US ||
       s_epoch!=amr_startup_action_epoch()){
        const uint16_t reason=s_ready?VT_REJECT_NOT_READY:s_block_reason;
        discard();s_ready=false;return reason;
    }
    return amr_startup_command_allowed(permits,now,0)?VT_REJECT_NONE:VT_REJECT_NOT_READY;
}
static amr_rc_t rejected(unsigned ch,uint16_t reason)
{
    s_channels[ch].status.rejected++;
    s_channels[ch].status.last_reject=reason;
    s_channels[ch].live=false;
    if(ch==0){cmd_snapshot_invalidate();}else{s_target=(amr_mechanism_velocity_t){0};}
    return reason==VT_REJECT_NONFINITE || reason==VT_REJECT_COMPONENT ||
        reason==VT_REJECT_REPRESENTATION?AMR_ERR_PARAM:AMR_ERR_NOT_READY;
}
/* Clamp finite SI values before multiplication, avoiding float/int overflow.
 * Conversion truncates toward zero. Nonfinite input was rejected by caller. */
static bool convert(double value,double scale,int64_t bound,int64_t *out,bool *clamped)
{
    const double limit=(double)bound/scale;
    if(value>limit){value=limit;*clamped=true;}
    else if(value < -limit){value=-limit;*clamped=true;}
    const double scaled=value*scale;
    if(!isfinite(scaled) || scaled>(double)INT32_MAX || scaled<(double)INT32_MIN){return false;}
    if(scaled>(double)bound){*out=bound;*clamped=true;}
    else if(scaled<-(double)bound){*out=-bound;*clamped=true;}
    else{*out=(int64_t)scaled;}
    return true;
}
static void accept(unsigned ch,amr_time_us_t now,bool clamped)
{
    channel_t *c=&s_channels[ch];c->received_at=now;c->have_sample=c->live=true;
    c->status.received++;if(clamped){c->status.clamped++;}
    c->status.timed_out=false;
}
amr_rc_t amr_velocity_topics_twist(const amr_twist_input_t *m,amr_time_us_t now)
{
    amr_critical_enter();
    if(m==NULL){amr_rc_t rc=rejected(0,VT_REJECT_REPRESENTATION);amr_critical_exit();return rc;}
    /* Differential drive consumes only linear.x/angular.z. Ignore other axes. */
    if(!isfinite(m->linear[0]) || !isfinite(m->angular[2])){
        amr_rc_t rc=rejected(0,VT_REJECT_NONFINITE);amr_critical_exit();return rc;
    }
    int64_t linear,angular;bool clamped=false;
    if(!convert(m->linear[0],1000,AMR_VT_CHASSIS_MM_S,&linear,&clamped) ||
       !convert(m->angular[2],1000,AMR_VT_CHASSIS_MRAD_S,&angular,&clamped)){
        amr_rc_t rc=rejected(0,VT_REJECT_REPRESENTATION);amr_critical_exit();return rc;
    }
    const uint16_t reason=permission(now,SS_P_CHASSIS);
    if(reason){amr_rc_t rc=rejected(0,reason);amr_critical_exit();return rc;}
    const cmd_chassis_t cmd={.linear=(int32_t)linear,.angular=(int32_t)angular,
        .mode=CMD_MODE_VELOCITY,.enable=true};
    if(++s_sequence==0){++s_sequence;}
    const amr_rc_t rc=cmd_snapshot_write_received_chassis(&cmd,s_sequence,now,AMR_TWIST_RX_TIMEOUT_US);
    if(rc==AMR_OK){accept(0,now,clamped);}else{(void)rejected(0,VT_REJECT_SAFETY);}
    amr_critical_exit();return rc;
}
amr_rc_t amr_velocity_topics_mechanism(const amr_mechanism_input_t *m,amr_time_us_t now)
{
    amr_critical_enter();
    if(m==NULL || !isfinite(m->lift_velocity) || !isfinite(m->rotate_velocity)){
        amr_rc_t rc=rejected(1,m?VT_REJECT_NONFINITE:VT_REJECT_REPRESENTATION);amr_critical_exit();return rc;
    }
    amr_mechanism_velocity_t target;bool clamped=false;
    if(!convert(m->lift_velocity,1000000,AMR_VT_LIFT_UM_S,&target.lift_um_s,&clamped) ||
       !convert(m->rotate_velocity,180000000.0/3.14159265358979323846,AMR_VT_ROTATE_UDEG_S,
                &target.rotate_udeg_s,&clamped)){
        amr_rc_t rc=rejected(1,VT_REJECT_REPRESENTATION);amr_critical_exit();return rc;
    }
    const uint16_t reason=permission(now,SS_P_LIFT_POSITION|SS_P_ROTATE_POSITION);
    if(reason){amr_rc_t rc=rejected(1,reason);amr_critical_exit();return rc;}
    s_target=target;accept(1,now,clamped);amr_critical_exit();return AMR_OK;
}
static void expire(amr_time_us_t now)
{
    for(unsigned i=0;i<2;i++){
        channel_t *c=&s_channels[i];
        c->status.age_ms=c->have_sample?amr_time_diff(now,c->received_at)/1000:UINT32_MAX;
        const uint32_t timeout=i==0?AMR_TWIST_RX_TIMEOUT_US:AMR_VELOCITY_RX_TIMEOUT_US;
        if(timeout!=0u && c->live && amr_time_diff(now,c->received_at)>=timeout){
            /* Normal end of a velocity stream. Only clear its speed, never
             * revoke readiness/references, increment rejects or latch a fault. */
            c->live=false;c->status.timed_out=false;
            /* Native chassis snapshots enforce their own expiry, including
             * bounded completion of an explicit zero ramp. Do not revoke it. */
            if(i==1){s_target=(amr_mechanism_velocity_t){0};}
        }
    }
}
bool amr_velocity_topics_read(amr_time_us_t now,amr_mechanism_velocity_t *out)
{
    if(out==NULL){return false;}
    amr_critical_enter();expire(now);
    const bool valid=permission(now,SS_P_LIFT_POSITION|SS_P_ROTATE_POSITION)==0 && s_channels[1].live;
    *out=valid?s_target:(amr_mechanism_velocity_t){0};
    amr_critical_exit();return valid;
}
void amr_velocity_topics_status(amr_time_us_t now,amr_velocity_channel_status_t out[2])
{
    if(out==NULL){return;}amr_critical_enter();
    for(unsigned i=0;i<2;i++){
        const channel_t *c=&s_channels[i];out[i]=c->status;
        out[i].age_ms=c->have_sample?amr_time_diff(now,c->received_at)/1000:UINT32_MAX;
        /* command_age_ms remains observable, ordinary idle is not an alarm. */
        out[i].timed_out=false;
    }
    amr_critical_exit();
}
