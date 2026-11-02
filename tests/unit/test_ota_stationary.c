#include "ota_stationary.h"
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
int main(void)
{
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
    puts("ota_stationary: all-axis measured-zero, freshness, fault, readonly, IO and wrap passed");return 0;
}
