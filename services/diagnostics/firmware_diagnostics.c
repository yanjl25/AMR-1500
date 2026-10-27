#include "firmware_diagnostics.h"
#include <string.h>
uint32_t amr_diagnostics_age(bool seen,amr_time_us_t stamp,amr_time_us_t now)
{return seen && amr_time_reached(now,stamp)?amr_time_diff(now,stamp)/1000u:UINT32_MAX;}
void amr_diagnostics_motor(const amr_motor_status_t *m,amr_time_us_t now,amr_diagnostic_motor_t *o)
{
    if(o==NULL){return;}memset(o,0,sizeof(*o));
    o->status_age_ms=o->feedback_age_ms=o->target_age_ms=UINT32_MAX;
    if(m==NULL){return;}
    o->status_age_ms=amr_diagnostics_age(m->sw_seen,m->last_sw,now);
    o->feedback_age_ms=amr_diagnostics_age(m->fb_seen,m->last_fb,now);
    o->target_age_ms=amr_diagnostics_age(m->target_cmd_seen,m->last_target_cmd,now);
    const bool online=m->online && amr_diagnostics_age(true,m->last_alive,now)<AMR_MOTOR_ALIVE_TIMEOUT_US/1000;
    o->status_valid=online && o->status_age_ms<1500;
    o->feedback_valid=online && o->feedback_age_ms<100;
    o->target_valid=online && o->target_age_ms<100;
    o->status_word=m->sw_seen?m->status_word:0;
    o->velocity_raw=m->fb_seen?m->velocity:0;
    o->target_raw=m->target_cmd_seen?m->target_cmd:0;
}
