#include "ota_stationary.h"
#include "firmware_diagnostics.h"
#include "safety_status.h"
static bool stationary(const amr_startup_status_t *s,const state_safety_t *io,
    const amr_motor_status_t motors[4],amr_time_us_t now,bool require_readonly,
    amr_ota_stationary_result_t *out)
{
    uint32_t axis=UINT32_MAX;
    if(out)*out=(amr_ota_stationary_result_t){AMR_OTA_STILL_OK,axis};
#define REJECT_IF(test,why) do { if(test){if(out)*out=(amr_ota_stationary_result_t){why,axis};return false;} } while(0)
    REJECT_IF(!s||!io||!motors,AMR_OTA_STILL_ARGUMENT);
    REJECT_IF(!s->enabled,AMR_OTA_STILL_DISABLED);
    REJECT_IF(require_readonly&&!s->readonly,AMR_OTA_STILL_READONLY);
    REJECT_IF(!s->have_sample,AMR_OTA_STILL_NO_SAMPLE);
    REJECT_IF(s->decision.permits,AMR_OTA_STILL_PERMITS);
    REJECT_IF(!amr_time_reached(now,s->stamp),AMR_OTA_STILL_SUPERVISOR_FUTURE);
    REJECT_IF(amr_time_diff(now,s->stamp)>=AMR_STARTUP_TTL_US,AMR_OTA_STILL_SUPERVISOR_STALE);
    REJECT_IF(!amr_safety_status_valid(io,now),AMR_OTA_STILL_SAFETY_INVALID);
    REJECT_IF(!io->estop,AMR_OTA_STILL_ESTOP);
    for(unsigned i=0;i<4;i++){
        axis=i;
        amr_diagnostic_motor_t v;amr_diagnostics_motor(&motors[i],now,&v);
        /* Walk drives can stop emitting TPDO at standstill; the existing
         * polled SDO speed is also an actual measurement (request timestamp).
         * Keep raw diagnostic TPDO semantics unchanged. Require at least one
         * fresh source and reject ANY fresh nonzero source, even if another
         * fresh source says zero. Mechanisms still require their TPDO. */
        const bool sdo=i<2 && motors[i].velocity_sdo_seen &&
            amr_time_reached(now,motors[i].last_velocity_sdo) &&
            amr_time_diff(now,motors[i].last_velocity_sdo)<100000u;
        REJECT_IF(!v.status_valid,AMR_OTA_STILL_MOTOR_STATUS);
        REJECT_IF(!v.feedback_valid&&!sdo,AMR_OTA_STILL_MOTOR_FEEDBACK);
        REJECT_IF(v.feedback_valid&&v.velocity_raw,AMR_OTA_STILL_TPDO_NONZERO);
        REJECT_IF(sdo&&motors[i].velocity_sdo,AMR_OTA_STILL_SDO_NONZERO);
        REJECT_IF(v.status_word&8u,AMR_OTA_STILL_MOTOR_FAULT);
        REJECT_IF(!motors[i].target_cmd_seen,AMR_OTA_STILL_TARGET_UNSEEN);
        REJECT_IF(motors[i].target_cmd,AMR_OTA_STILL_TARGET_NONZERO);
        REJECT_IF(!amr_time_reached(now,motors[i].last_target_cmd),AMR_OTA_STILL_TARGET_FUTURE);
    }
#undef REJECT_IF
    return true;
}
bool amr_ota_stationary(const amr_startup_status_t *s,const state_safety_t *io,
    const amr_motor_status_t motors[4],amr_time_us_t now){return stationary(s,io,motors,now,true,NULL);}
bool amr_ota_query_stationary(const amr_startup_status_t *s,const state_safety_t *io,
    const amr_motor_status_t motors[4],amr_time_us_t now){return stationary(s,io,motors,now,false,NULL);}
bool amr_ota_query_stationary_reason(const amr_startup_status_t *s,const state_safety_t *io,
    const amr_motor_status_t motors[4],amr_time_us_t now,amr_ota_stationary_result_t *out)
{return stationary(s,io,motors,now,false,out);}
