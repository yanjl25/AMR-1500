#include "ota_stationary.h"
#include "firmware_diagnostics.h"
#include "safety_status.h"

static int32_t mechanism_limit(const mechanism_action_scale_t *scale, uint32_t speed)
{
    if(!scale || !scale->measured || scale->physical_units_per_rev<=0 ||
       scale->velocity_units_per_rpm<=0)return 0;
    const uint64_t raw=(uint64_t)speed*60u*(uint32_t)scale->velocity_units_per_rpm/
        (uint32_t)scale->physical_units_per_rev;
    return raw<=INT32_MAX?(int32_t)raw:0;
}

bool amr_ota_speed_limits_init(amr_ota_speed_limits_t *out,const amr_chassis_params_t *chassis,
    const mechanism_action_scale_t *lift,const mechanism_action_scale_t *rotate)
{
    if(!out)return false;
    *out=(amr_ota_speed_limits_t){0};
    if(!chassis || !chassis->measured || chassis->wheel_radius<=0 ||
       !chassis->gear_num || !chassis->gear_den)return false;
    /* 10 mm/s per wheel, 1000 um/s lift and 2000 mdeg/s at the tray. */
    const uint64_t wheel_num=UINT64_C(10)*60u*AMR_CHASSIS_INC_PER_RPM*1000u;
    const uint64_t wheel_den=(uint64_t)AMR_CHASSIS_TWO_PI_MILLI*(uint32_t)chassis->wheel_radius;
    if(chassis->gear_num>UINT64_MAX/wheel_num || chassis->gear_den>UINT64_MAX/wheel_den)return false;
    const uint64_t wheel=wheel_num*chassis->gear_num/(wheel_den*chassis->gear_den);
    const int32_t lift_raw=mechanism_limit(lift,1000u);
    const int32_t rotate_raw=mechanism_limit(rotate,2000u);
    if(!wheel || wheel>INT32_MAX || !lift_raw || !rotate_raw)return false;
    *out=(amr_ota_speed_limits_t){.raw={(int32_t)wheel,(int32_t)wheel,lift_raw,rotate_raw},.valid=true};
    return true;
}

static bool stationary(const amr_startup_status_t *s,const state_safety_t *io,
    const amr_motor_status_t motors[4],amr_time_us_t now,bool require_readonly,
    const amr_ota_speed_limits_t *limits,amr_ota_stationary_result_t *out)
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
        const int32_t limit=limits?limits->raw[i]:0;
        REJECT_IF(limit<0,AMR_OTA_STILL_ARGUMENT);
        amr_diagnostic_motor_t v;amr_diagnostics_motor(&motors[i],now,&v);
        /* Walk drives can stop emitting TPDO at standstill; the existing
         * polled SDO speed is also an actual measurement (request timestamp).
         * Keep raw diagnostic TPDO semantics unchanged. Require at least one
         * fresh source and reject ANY fresh out-of-range source, even if
         * another source passes. Mechanisms still require their TPDO. */
        const bool sdo=i<2 && motors[i].velocity_sdo_seen &&
            amr_time_reached(now,motors[i].last_velocity_sdo) &&
            amr_time_diff(now,motors[i].last_velocity_sdo)<100000u;
        REJECT_IF(!v.status_valid,AMR_OTA_STILL_MOTOR_STATUS);
        REJECT_IF(!v.feedback_valid&&!sdo,AMR_OTA_STILL_MOTOR_FEEDBACK);
        REJECT_IF(v.feedback_valid&&(v.velocity_raw < -limit || v.velocity_raw > limit),
                  AMR_OTA_STILL_TPDO_NONZERO);
        REJECT_IF(sdo&&(motors[i].velocity_sdo < -limit || motors[i].velocity_sdo > limit),
                  AMR_OTA_STILL_SDO_NONZERO);
        REJECT_IF(v.status_word&8u,AMR_OTA_STILL_MOTOR_FAULT);
        REJECT_IF(!motors[i].target_cmd_seen,AMR_OTA_STILL_TARGET_UNSEEN);
        REJECT_IF(motors[i].target_cmd,AMR_OTA_STILL_TARGET_NONZERO);
        REJECT_IF(!amr_time_reached(now,motors[i].last_target_cmd),AMR_OTA_STILL_TARGET_FUTURE);
    }
#undef REJECT_IF
    return true;
}
bool amr_ota_stationary(const amr_startup_status_t *s,const state_safety_t *io,
    const amr_motor_status_t motors[4],amr_time_us_t now){return stationary(s,io,motors,now,true,NULL,NULL);}
bool amr_ota_query_stationary(const amr_startup_status_t *s,const state_safety_t *io,
    const amr_motor_status_t motors[4],amr_time_us_t now){return stationary(s,io,motors,now,false,NULL,NULL);}
bool amr_ota_query_stationary_reason(const amr_startup_status_t *s,const state_safety_t *io,
    const amr_motor_status_t motors[4],amr_time_us_t now,amr_ota_stationary_result_t *out)
{return stationary(s,io,motors,now,false,NULL,out);}

bool amr_ota_stationary_with_limits(const amr_startup_status_t *s,const state_safety_t *io,
    const amr_motor_status_t motors[4],amr_time_us_t now,const amr_ota_speed_limits_t *limits,
    amr_ota_stationary_result_t *out)
{
    if(!limits || !limits->valid){
        if(out)*out=(amr_ota_stationary_result_t){AMR_OTA_STILL_ARGUMENT,UINT32_MAX};
        return false;
    }
    return stationary(s,io,motors,now,false,limits,out);
}
