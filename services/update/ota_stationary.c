#include "ota_stationary.h"
#include "firmware_diagnostics.h"
#include "safety_status.h"
bool amr_ota_stationary(const amr_startup_status_t *s,const state_safety_t *io,
                        const amr_motor_status_t motors[4],amr_time_us_t now)
{
    if(!s||!io||!motors||!s->enabled||!s->readonly||!s->have_sample||s->decision.permits||
       !amr_time_reached(now,s->stamp)||amr_time_diff(now,s->stamp)>=AMR_STARTUP_TTL_US||
       !amr_safety_status_valid(io,now)||!io->estop)return false;
    for(unsigned i=0;i<4;i++){
        amr_diagnostic_motor_t v;amr_diagnostics_motor(&motors[i],now,&v);
        if(!v.status_valid||!v.feedback_valid||v.velocity_raw|| (v.status_word&8u) ||
           !motors[i].target_cmd_seen||motors[i].target_cmd||
           !amr_time_reached(now,motors[i].last_target_cmd))return false;
    }
    return true;
}
