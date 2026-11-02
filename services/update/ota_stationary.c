#include "ota_stationary.h"
#include "firmware_diagnostics.h"
#include "safety_status.h"
static bool stationary(const amr_startup_status_t *s,const state_safety_t *io,
                        const amr_motor_status_t motors[4],amr_time_us_t now,bool require_readonly)
{
    if(!s||!io||!motors||!s->enabled||(require_readonly&&!s->readonly)||!s->have_sample||s->decision.permits||
       !amr_time_reached(now,s->stamp)||amr_time_diff(now,s->stamp)>=AMR_STARTUP_TTL_US||
       !amr_safety_status_valid(io,now)||!io->estop)return false;
    for(unsigned i=0;i<4;i++){
        amr_diagnostic_motor_t v;amr_diagnostics_motor(&motors[i],now,&v);
        /* Walk drives can stop emitting TPDO at standstill; the existing
         * polled SDO speed is also an actual measurement (request timestamp).
         * Keep raw diagnostic TPDO semantics unchanged. Require at least one
         * fresh source and reject ANY fresh nonzero source, even if another
         * fresh source says zero. Mechanisms still require their TPDO. */
        const bool sdo=i<2 && motors[i].velocity_sdo_seen &&
            amr_time_reached(now,motors[i].last_velocity_sdo) &&
            amr_time_diff(now,motors[i].last_velocity_sdo)<100000u;
        if(!v.status_valid||(!v.feedback_valid&&!sdo)||
           (v.feedback_valid&&v.velocity_raw)||(sdo&&motors[i].velocity_sdo)|| (v.status_word&8u) ||
           !motors[i].target_cmd_seen||motors[i].target_cmd||
           !amr_time_reached(now,motors[i].last_target_cmd))return false;
    }
    return true;
}
bool amr_ota_stationary(const amr_startup_status_t *s,const state_safety_t *io,
    const amr_motor_status_t motors[4],amr_time_us_t now){return stationary(s,io,motors,now,true);}
bool amr_ota_query_stationary(const amr_startup_status_t *s,const state_safety_t *io,
    const amr_motor_status_t motors[4],amr_time_us_t now){return stationary(s,io,motors,now,false);}
