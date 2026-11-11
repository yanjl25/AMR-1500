#include "ota_stationary.h"
#include "firmware_diagnostics.h"
#include "safety_status.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#define CHECK(x) do{if(!(x)){fprintf(stderr,"line %d\n",__LINE__);exit(1);}}while(0)
static amr_startup_status_t s;
static state_safety_t io;
static amr_motor_status_t motors[4];
static void initialize(uint32_t now)
{
    memset(&s,0,sizeof s);memset(&io,0,sizeof io);memset(motors,0,sizeof motors);
    s.enabled=s.readonly=s.have_sample=true;s.stamp=now;
    io.sampled=io.io_valid=io.estop=true;io.stamp=now;
    for(unsigned i=0;i<4;i++){
        motors[i].online=motors[i].sw_seen=motors[i].fb_seen=motors[i].target_cmd_seen=true;
        motors[i].last_alive=motors[i].last_sw=motors[i].last_fb=motors[i].last_target_cmd=now;
    }
}

/* Frozen pre-instrumentation oracle: exercise semantic preservation, including
 * stale/future and wrap cases. Never used in firmware. */
static bool legacy_stationary(const amr_startup_status_t *s,const state_safety_t *io,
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
static void reason_cases(void)
{
    uint32_t now=1000000u;
    amr_ota_stationary_result_t out;
#define REASON(field,value,why,which) do {initialize(now);field=value;CHECK(!amr_ota_query_stationary_reason(&s,&io,motors,now,&out));CHECK(out.reason==why&&out.axis==which);}while(0)
    REASON(s.enabled,false,AMR_OTA_STILL_DISABLED,UINT32_MAX);
    REASON(s.have_sample,false,AMR_OTA_STILL_NO_SAMPLE,UINT32_MAX);
    REASON(s.decision.permits,1,AMR_OTA_STILL_PERMITS,UINT32_MAX);
    REASON(s.stamp,now+1,AMR_OTA_STILL_SUPERVISOR_FUTURE,UINT32_MAX);
    REASON(s.stamp,now-30000,AMR_OTA_STILL_SUPERVISOR_STALE,UINT32_MAX);
    REASON(io.io_valid,false,AMR_OTA_STILL_SAFETY_INVALID,UINT32_MAX);
    REASON(io.estop,false,AMR_OTA_STILL_ESTOP,UINT32_MAX);
    for(unsigned i=0;i<4;i++){
        REASON(motors[i].online,false,AMR_OTA_STILL_MOTOR_STATUS,i);
        REASON(motors[i].last_fb,now-100000,AMR_OTA_STILL_MOTOR_FEEDBACK,i);
        REASON(motors[i].velocity,-1,AMR_OTA_STILL_TPDO_NONZERO,i);
        REASON(motors[i].status_word,8,AMR_OTA_STILL_MOTOR_FAULT,i);
        REASON(motors[i].target_cmd_seen,false,AMR_OTA_STILL_TARGET_UNSEEN,i);
        REASON(motors[i].target_cmd,1,AMR_OTA_STILL_TARGET_NONZERO,i);
        REASON(motors[i].last_target_cmd,now+1,AMR_OTA_STILL_TARGET_FUTURE,i);
        if(i<2){
            initialize(now);motors[i].velocity_sdo_seen=true;
            motors[i].last_velocity_sdo=now;motors[i].velocity_sdo=1;
            CHECK(!amr_ota_query_stationary_reason(&s,&io,motors,now,&out));
            CHECK(out.reason==AMR_OTA_STILL_SDO_NONZERO&&out.axis==i);
        }
    }
#undef REASON
    CHECK(!amr_ota_query_stationary_reason(NULL,&io,motors,now,&out));
    CHECK(out.reason==AMR_OTA_STILL_ARGUMENT&&out.axis==UINT32_MAX);
    initialize(now);CHECK(amr_ota_query_stationary_reason(&s,&io,motors,now,&out));
    CHECK(out.reason==AMR_OTA_STILL_OK&&out.axis==UINT32_MAX);
    CHECK(amr_ota_query_stationary_reason(&s,&io,motors,now,NULL));
    /* Existing first-failure order must be stable when multiple inputs fail. */
    s.stamp=now-30000;motors[0].velocity=1;
    CHECK(!amr_ota_query_stationary_reason(&s,&io,motors,now,&out));
    CHECK(out.reason==AMR_OTA_STILL_SUPERVISOR_STALE&&out.axis==UINT32_MAX);
    for(unsigned n=0;n<3000;n++){
        now=UINT32_C(1664525)*now+UINT32_C(1013904223);initialize(now);
        unsigned i=n%4;
        switch((n/4)%22){
        case 0:s.enabled=false;break;case 1:s.readonly=false;break;
        case 2:s.have_sample=false;break;case 3:s.decision.permits=1;break;
        case 4:s.stamp=now-30000;break;case 5:s.stamp=now+1;break;
        case 6:io.io_valid=false;break;case 7:io.estop=false;break;
        case 8:io.stamp=now-100000;break;case 9:motors[i].online=false;break;
        case 10:motors[i].sw_seen=false;break;case 11:motors[i].last_fb=now-100000;break;
        case 12:motors[i].last_fb=now+1;break;case 13:motors[i].velocity=1;break;
        case 14:motors[i].velocity=-1;break;case 15:motors[i].target_cmd_seen=false;break;
        case 16:motors[i].target_cmd=1;break;case 17:motors[i].last_target_cmd=now+1;break;
        case 18:motors[i].status_word=8;break;
        case 19:motors[i].last_fb=now-100000;motors[i].velocity_sdo_seen=true;motors[i].last_velocity_sdo=now;break;
        case 20:motors[i].velocity_sdo_seen=true;motors[i].last_velocity_sdo=now;motors[i].velocity_sdo=-1;break;
        default:break;
        }
        bool expected=legacy_stationary(&s,&io,motors,now,false);
        CHECK(amr_ota_query_stationary_reason(&s,&io,motors,now,&out)==expected);
        CHECK(amr_ota_query_stationary(&s,&io,motors,now)==expected);
        CHECK(amr_ota_stationary(&s,&io,motors,now)==legacy_stationary(&s,&io,motors,now,true));
    }
}

int main(void)
{
    reason_cases();
    uint32_t now=1000000;initialize(now);CHECK(amr_ota_stationary(&s,&io,motors,now));
    for(unsigned i=0;i<4;i++){
        initialize(now);motors[i].velocity=1;CHECK(!amr_ota_stationary(&s,&io,motors,now));
        initialize(now);motors[i].velocity=-1;CHECK(!amr_ota_stationary(&s,&io,motors,now));
        initialize(now);motors[i].fb_seen=false;CHECK(!amr_ota_stationary(&s,&io,motors,now));
        initialize(now);motors[i].last_fb=now-100000;CHECK(!amr_ota_stationary(&s,&io,motors,now));
        initialize(now);motors[i].last_fb=now+1;CHECK(!amr_ota_stationary(&s,&io,motors,now));
        initialize(now);motors[i].target_cmd_seen=false;CHECK(!amr_ota_stationary(&s,&io,motors,now));
        initialize(now);motors[i].target_cmd=1;CHECK(!amr_ota_stationary(&s,&io,motors,now));
        initialize(now);motors[i].online=false;CHECK(!amr_ota_stationary(&s,&io,motors,now));
        initialize(now);motors[i].status_word=8;CHECK(!amr_ota_stationary(&s,&io,motors,now));
    }
    initialize(now);s.readonly=false;CHECK(!amr_ota_stationary(&s,&io,motors,now));
    CHECK(amr_ota_query_stationary(&s,&io,motors,now));
    s.decision.permits=1;CHECK(!amr_ota_query_stationary(&s,&io,motors,now));s.decision.permits=0;
    io.estop=false;CHECK(!amr_ota_query_stationary(&s,&io,motors,now));io.estop=true;
    motors[3].fb_seen=false;CHECK(!amr_ota_query_stationary(&s,&io,motors,now));
    initialize(now);s.decision.permits=1;CHECK(!amr_ota_stationary(&s,&io,motors,now));
    initialize(now);s.stamp=now-30000;CHECK(!amr_ota_stationary(&s,&io,motors,now));
    /* Standstill walk TPDO expires while real SDO polling continues. */
    for(unsigned i=0;i<4;i++){
        initialize(now);motors[i].last_fb=now-100000;
        motors[i].velocity_sdo_seen=true;motors[i].last_velocity_sdo=now-50000;
        CHECK(amr_ota_stationary(&s,&io,motors,now)==(i<2));
        CHECK(amr_ota_query_stationary(&s,&io,motors,now)==(i<2));
        motors[i].velocity_sdo=1;CHECK(!amr_ota_stationary(&s,&io,motors,now));
        motors[i].velocity_sdo=-1;CHECK(!amr_ota_stationary(&s,&io,motors,now));
        motors[i].velocity_sdo=0;motors[i].last_velocity_sdo=now-100000;
        CHECK(!amr_ota_stationary(&s,&io,motors,now));
        motors[i].last_velocity_sdo=now+1;CHECK(!amr_ota_stationary(&s,&io,motors,now));
        initialize(now);motors[i].velocity_sdo_seen=true;motors[i].last_velocity_sdo=now;
        motors[i].velocity=1;CHECK(!amr_ota_stationary(&s,&io,motors,now));
        motors[i].velocity=0;motors[i].velocity_sdo=-1;
        CHECK(amr_ota_stationary(&s,&io,motors,now)==(i>=2));
    }
    initialize(now);motors[0].last_fb=now-100000;motors[0].velocity_sdo_seen=true;
    motors[0].last_velocity_sdo=now;motors[0].online=false;
    CHECK(!amr_ota_stationary(&s,&io,motors,now));
    initialize(50000);motors[0].last_fb=50000-100000u;
    motors[0].velocity_sdo_seen=true;motors[0].last_velocity_sdo=UINT32_MAX-100;
    CHECK(amr_ota_stationary(&s,&io,motors,50000));
    initialize(now);io.io_valid=false;CHECK(!amr_ota_stationary(&s,&io,motors,now));
    initialize(now);io.estop=false;CHECK(!amr_ota_stationary(&s,&io,motors,now));
    initialize(now);io.stamp=now-100000;CHECK(!amr_ota_stationary(&s,&io,motors,now));
    initialize(UINT32_MAX-100);CHECK(amr_ota_stationary(&s,&io,motors,5));
    CHECK(!amr_ota_stationary(NULL,&io,motors,now));
    const amr_chassis_params_t chassis={
        .measured=true,.wheel_radius=100,.track_width=785,.gear_num=227,.gear_den=100};
    const mechanism_action_scale_t lift={
        .measured=true,.physical_units_per_rev=5288,.velocity_units_per_rpm=17942};
    const mechanism_action_scale_t rotate={
        .measured=true,.physical_units_per_rev=10202,.velocity_units_per_rpm=17942};
    amr_ota_speed_limits_t limits;
    CHECK(amr_ota_speed_limits_init(&limits,&chassis,&lift,&rotate));
    CHECK(limits.raw[0]==38893 && limits.raw[1]==38893 &&
          limits.raw[2]==203577 && limits.raw[3]==211040);
    for(unsigned i=0;i<4;i++){
        initialize(now);
        motors[i].velocity=limits.raw[i];
        CHECK(amr_ota_stationary_with_limits(&s,&io,motors,now,&limits,NULL));
        CHECK(!amr_ota_query_stationary(&s,&io,motors,now));
        motors[i].velocity=-limits.raw[i];
        CHECK(amr_ota_stationary_with_limits(&s,&io,motors,now,&limits,NULL));
        motors[i].velocity=limits.raw[i]+1;
        CHECK(!amr_ota_stationary_with_limits(&s,&io,motors,now,&limits,NULL));
        motors[i].velocity=-limits.raw[i]-1;
        CHECK(!amr_ota_stationary_with_limits(&s,&io,motors,now,&limits,NULL));
        motors[i].velocity=INT32_MIN;
        CHECK(!amr_ota_stationary_with_limits(&s,&io,motors,now,&limits,NULL));
    }
    initialize(now);
    motors[0].velocity_sdo_seen=true;
    motors[0].last_velocity_sdo=now;
    motors[0].velocity_sdo=limits.raw[0]+1;
    CHECK(!amr_ota_stationary_with_limits(&s,&io,motors,now,&limits,NULL));
    motors[0].velocity_sdo=limits.raw[0];
    motors[0].last_fb=now-100000u;
    CHECK(amr_ota_stationary_with_limits(&s,&io,motors,now,&limits,NULL));
    motors[0].last_velocity_sdo=now+1;
    CHECK(!amr_ota_stationary_with_limits(&s,&io,motors,now,&limits,NULL));
    CHECK(!amr_ota_speed_limits_init(&limits,&chassis,&lift,NULL));
    initialize(now);
    CHECK(!amr_ota_stationary_with_limits(&s,&io,motors,now,&limits,NULL));
    puts("ota_stationary: strict and tolerance policies, raw bounds, feedback, faults and wrap passed");
    return 0;
}
