#include "ota_trial.h"
#include "ota_trial_board.h"
#include "ota_handoff.h"
#include "startup_supervisor.h"
#include "safety_supervisor.h"
#include "safety_channel.h"
#include "state_snapshot.h"
#include "host_link.h"
#include "bms_motion_guard.h"
#include "mechanism_boot.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#define CHECK(x) do{++checks;if(!(x)){fprintf(stderr,"%d: %s\n",__LINE__,#x);exit(1);}}while(0)
static unsigned checks,resets,writes;
static uint8_t memory[128];static uint32_t hal_ms;
uint32_t HAL_GetTick(void){return hal_ms;}
void amr_ota_port_read_handoff(uint8_t out[64]){memcpy(out,memory,64);}
void amr_ota_port_write_handoff(const uint8_t in[64]){memcpy(memory,in,64);}
void amr_ota_port_read_request(uint8_t out[32]){memcpy(out,memory+64,32);}
void amr_ota_port_write_request(const uint8_t in[32]){memcpy(memory+64,in,32);++writes;}
void amr_ota_port_clear_request(void){memset(memory+64,0,4);}
void amr_ota_port_reset(void){++resets;}
static amr_ota_handoff_t handoff(void)
{return (amr_ota_handoff_t){AMR_OTA_HANDOFF_TRIAL,7,9,{1024,1234,2,401,AMR_OTA_APP_BASE},55,false};}
static const amr_ota_trial_health_t good={true,true,true,true};
static void codecs(void)
{
    amr_ota_handoff_t h=handoff(),decoded;uint8_t bytes[64],reqbytes[32];
    CHECK(amr_ota_handoff_encode(&h,bytes));CHECK(amr_ota_handoff_decode(bytes,&decoded));
    for(unsigned i=0;i<64;++i){bytes[i]^=1;CHECK(!amr_ota_handoff_decode(bytes,&decoded));bytes[i]^=1;}
    bytes[8]=0;bytes[9]=1; /* 0x100 must not truncate to an 8-bit enum on ARM. */
    uint32_t crc=amr_ota_crc32(bytes,60);for(unsigned i=0;i<4;++i)bytes[60+i]=(uint8_t)(crc>>(8*i));
    CHECK(!amr_ota_handoff_decode(bytes,&decoded));
    amr_ota_confirm_request_t r={7,9,1234,2,1000,1000},out;
    CHECK(amr_ota_request_encode(&r,reqbytes));CHECK(amr_ota_request_decode(reqbytes,&out));
    for(unsigned i=0;i<32;++i){reqbytes[i]^=1;CHECK(!amr_ota_request_decode(reqbytes,&out));reqbytes[i]^=1;}
    amr_ota_metadata_t m={0};m.state=AMR_OTA_TRIAL;m.generation=9;m.trial_attempts=1;m.candidate=h.image;
    CHECK(!amr_ota_request_matches(&h,&r,&m,true));h.application_entered=true;
    CHECK(amr_ota_request_matches(&h,&r,&m,true));CHECK(!amr_ota_request_matches(&h,&r,&m,false));
    ++r.epoch;CHECK(!amr_ota_request_matches(&h,&r,&m,true));--r.epoch;
    ++r.generation;CHECK(!amr_ota_request_matches(&h,&r,&m,true));--r.generation;
    ++r.image_crc;CHECK(!amr_ota_request_matches(&h,&r,&m,true));--r.image_crc;
    ++r.version;CHECK(!amr_ota_request_matches(&h,&r,&m,true));--r.version;
    ++m.candidate.size;CHECK(!amr_ota_request_matches(&h,&r,&m,true));--m.candidate.size;
    r.healthy_ms=999;CHECK(!amr_ota_request_encode(&r,reqbytes));r.healthy_ms=1000;
    r.elapsed_ms=60000;CHECK(!amr_ota_request_encode(&r,reqbytes));r.elapsed_ms=1000;
    CHECK(amr_ota_request_encode(&r,reqbytes));
    /* Every incomplete word-commit must be invalid; magic is written last. */
    for(unsigned cut=0;cut<8;++cut){
        uint8_t torn[32]={0};
        for(unsigned word=1;word<=cut;++word)memcpy(torn+4*word,reqbytes+4*word,4);
        CHECK(!amr_ota_request_decode(torn,&out));
    }
    CHECK(amr_ota_request_decode(reqbytes,&out));
}
static void policy(void)
{
    amr_ota_handoff_t h=handoff();amr_ota_trial_t s;
    amr_ota_trial_begin(&s,&h,0);
    for(uint32_t now=0;now<1000;now+=10)CHECK(amr_ota_trial_step(&s,now,&good)==AMR_TRIAL_WAIT);
    CHECK(amr_ota_trial_step(&s,999,&good)==AMR_TRIAL_WAIT);
    CHECK(amr_ota_trial_step(&s,1000,&good)==AMR_TRIAL_CONFIRM_RESET);
    CHECK(amr_ota_trial_readonly(&s));CHECK(s.request.elapsed_ms==1000);
    CHECK(amr_ota_trial_step(&s,2000,&good)==AMR_TRIAL_WAIT);
    for(unsigned field=0;field<4;++field){
        amr_ota_trial_begin(&s,&h,0);amr_ota_trial_health_t health=good;
        for(uint32_t now=0;now<=1500;now+=10){
            health=good;
            if(now==500){if(field==0)health.tasks_ok=false;else if(field==1)health.config_ok=false;
                else if(field==2)health.io_ok=false;else health.drives_ok=false;}
            CHECK(amr_ota_trial_step(&s,now,&health)==AMR_TRIAL_WAIT);
        }
        CHECK(amr_ota_trial_step(&s,1510,&good)==AMR_TRIAL_CONFIRM_RESET);
    }
    amr_ota_trial_begin(&s,&h,0);
    for(uint32_t now=59000;now<60000;now+=10)CHECK(amr_ota_trial_step(&s,now,&good)==AMR_TRIAL_WAIT);
    CHECK(amr_ota_trial_step(&s,60000,&good)==AMR_TRIAL_TIMEOUT_RESET);
    CHECK(amr_ota_trial_step(&s,60010,&good)==AMR_TRIAL_WAIT);
    amr_ota_trial_begin(&s,&h,0);
    for(uint32_t now=58999;now<59999;now+=10)CHECK(amr_ota_trial_step(&s,now,&good)==AMR_TRIAL_WAIT);
    CHECK(amr_ota_trial_step(&s,59999,&good)==AMR_TRIAL_CONFIRM_RESET);
    amr_ota_trial_begin(&s,&h,0);
    for(uint32_t now=0;now<1000;now+=10)(void)amr_ota_trial_step(&s,now,&good);
    CHECK(amr_ota_trial_step(&s,1051,&good)==AMR_TRIAL_WAIT);
    for(uint32_t now=1061;now<2051;now+=10)CHECK(amr_ota_trial_step(&s,now,&good)==AMR_TRIAL_WAIT);
    CHECK(amr_ota_trial_step(&s,2051,&good)==AMR_TRIAL_CONFIRM_RESET);
    uint32_t start=UINT32_MAX-100u;amr_ota_trial_begin(&s,&h,start);
    for(uint32_t dt=0;dt<1000;dt+=10)CHECK(amr_ota_trial_step(&s,start+dt,&good)==AMR_TRIAL_WAIT);
    CHECK(amr_ota_trial_step(&s,start+1000,&good)==AMR_TRIAL_CONFIRM_RESET);
    amr_ota_trial_begin(&s,NULL,0);CHECK(amr_ota_trial_readonly(&s));
    CHECK(amr_ota_trial_step(&s,59999,&good)==AMR_TRIAL_WAIT);
    CHECK(amr_ota_trial_step(&s,60000,&good)==AMR_TRIAL_TIMEOUT_RESET);
}
static void board_init(amr_ota_handoff_kind_t kind)
{
    amr_ota_handoff_t h=handoff();h.kind=kind;
    memset(memory,0,sizeof memory);CHECK(amr_ota_handoff_encode(&h,memory));
    hal_ms=0;resets=writes=0;amr_ota_app_early_init();
}
static void adapter(void)
{
    bool migration=AMR_OTA_MIGRATION_READONLY!=0;
    board_init(AMR_OTA_HANDOFF_CONFIRMED);CHECK(amr_ota_app_readonly()==migration&&amr_ota_app_manual_required()==migration);
    board_init(AMR_OTA_HANDOFF_JUST_CONFIRMED);CHECK(amr_ota_app_readonly()==migration&&amr_ota_app_manual_required());
    amr_ota_app_early_init();CHECK(amr_ota_app_readonly()); /* No fresh Boot handoff. */
    board_init(AMR_OTA_HANDOFF_TRIAL);CHECK(amr_ota_app_readonly()&&amr_ota_app_manual_required());
    for(uint32_t now=0;now<=1000;now+=10){hal_ms=now;amr_ota_app_observe(now,&good);}
    CHECK(resets==1&&writes==1&&amr_ota_app_readonly());
    amr_ota_confirm_request_t request;CHECK(amr_ota_request_decode(memory+64,&request));
    CHECK(request.elapsed_ms==1000&&request.healthy_ms==1000);
    hal_ms=2000;amr_ota_app_observe(2000,&good);CHECK(resets==1&&writes==1);
    board_init(AMR_OTA_HANDOFF_TRIAL);amr_ota_trial_health_t bad=good;bad.drives_ok=false;
    /* Frozen HAL clock: the kernel deadline still forces rollback reset. */
    for(uint32_t now=0;now<=60000;now+=10)amr_ota_app_observe(now,&bad);
    CHECK(resets==1&&writes==0&&amr_ota_app_phase==AMR_TRIAL_EXPIRED);
    CHECK(!amr_ota_request_decode(memory+64,&request));
}
static ss_input_t input;static uint32_t stamp;static amr_startup_status_t status;
static void gate_tick(bool key)
{
    stamp+=10000;input.now_us=input.io_stamp_us=input.drive_stamp_us=input.hold_stamp_us=stamp;
    input.reset_pressed=key;bool causes[AMR_SSRC_COUNT]={false};
    CHECK(amr_safety_update(causes)==AMR_OK);CHECK(amr_startup_update(&input)==AMR_OK);amr_startup_read(&status);
}
static void gate_begin(void)
{
    amr_safety_init();state_snapshot_init();amr_host_link_init();amr_safety_channel_init();
    amr_host_link_set_online(true);amr_bms_motion_guard_init(false);stamp=1000000;
    memset(&input,0,sizeof input);input.config_valid=input.system_healthy=input.io_valid=true;
    input.drives_valid=input.drives_healthy=input.hold_valid=input.stationary=input.zero_targets=input.holding=true;
    input.agent_online=input.time_synced=true;input.session_id=1;
    amr_startup_config_t cfg={.readonly=amr_ota_app_readonly(),.in03_enabled=true,
        .require_manual_boot=amr_ota_app_manual_required(),.timing={100000,1500000,100000,3000000,50000,1000000}};
    CHECK(amr_startup_init(&cfg)==AMR_OK);for(unsigned i=0;i<7;++i)gate_tick(false);
}
static void gate_key(void)
{for(unsigned i=0;i<7;++i)gate_tick(true);for(unsigned i=0;i<10;++i)gate_tick(false);}
static void startup_chain(void)
{
    board_init(AMR_OTA_HANDOFF_TRIAL);gate_begin();gate_key();
    CHECK(status.readonly&&status.decision.permits==0&&status.reset_accepted==0);
    CHECK(status.last_reset_blocks&SS_B_REFERENCE);
    mechanism_boot_t boot;amr_mechanism_boot_init(&boot);
    mechanism_boot_input_t in={.online=true,.rearmed=true,.recovery_epoch=1,
        .lift={.boot_generation=1,.phase=MECHANISM_UNHOMED},.rotate={.boot_generation=1,.phase=MECHANISM_UNHOMED},
        .lift_stopped=true,.lift_holding=true,.rotate_stopped=true,.rotate_holding=true,
        .lift_feedback_valid=true,.rotate_feedback_valid=true};
    in.permitted=amr_startup_permitted(SS_P_LIFT_HOME|SS_P_ROTATE_HOME,stamp);
    amr_mechanism_boot_step(&boot,&in,stamp);CHECK(boot.phase==MB_WAITING&&!boot.send_lift&&!boot.send_rotate);
    board_init(AMR_OTA_HANDOFF_JUST_CONFIRMED);gate_begin();CHECK(status.decision.permits==0);
    gate_key();CHECK(status.reset_accepted==0);
    CHECK(status.last_reset_blocks&SS_B_REFERENCE);
    CHECK(!amr_startup_permitted(SS_P_LIFT_HOME|SS_P_ROTATE_HOME,stamp));
    in.permitted=false;amr_mechanism_boot_step(&boot,&in,stamp);
    CHECK(!boot.send_lift&&!boot.send_rotate);
    /* References must come from a separate trusted initialization, never be
     * manufactured by IN03. Recovery of referenced axes preserves HOME epoch. */
    input.remote_references_valid=true;
    input.lift_homed=input.lift_position_valid=true;
    input.rotate_homed=input.rotate_position_valid=true;
    const uint32_t epoch=amr_startup_recovery_epoch();
    gate_key();CHECK(status.reset_accepted==1);
    CHECK(amr_startup_recovery_epoch()==epoch);
    CHECK(amr_startup_permitted(SS_P_LIFT_POSITION|SS_P_ROTATE_POSITION,stamp)==
          (AMR_OTA_MIGRATION_READONLY==0));
}
int main(void)
{codecs();policy();adapter();startup_chain();printf("OTA trial: %u checks; migration_readonly=%d; reference-guarded IN03 chain PASS\n",checks,AMR_OTA_MIGRATION_READONLY);return 0;}
