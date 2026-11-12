#include "startup_supervisor.h"
#include "safety_supervisor.h"
#include "safety_channel.h"
#include "safety_status.h"
#include "cmd_snapshot.h"
#include "host_link.h"
#include "state_snapshot.h"
#include "bms_motion_guard.h"
#include "lift_runtime.h"
#include "rotate_runtime.h"
#include "rotate_config.h"
#include "lift_config.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static unsigned checks;
#define CHECK(x) do { ++checks; if (!(x)) { \
    fprintf(stderr,"FAIL %s:%d: %s\n",__FILE__,__LINE__,#x); exit(1); } } while(0)
static ss_input_t in;
static amr_startup_status_t view;
static bool active[AMR_SSRC_COUNT];
static state_bms_t battery;
static uint32_t now;
static void tick(uint32_t dt)
{
    now+=dt;
    in.now_us=in.io_stamp_us=in.drive_stamp_us=in.hold_stamp_us=in.bms_stamp_us=now;
    battery.sample_stamp=battery.monitor_stamp=battery.temperature_stamp=now;
    battery.soc_permille=in.soc_permille;
    state_snapshot_set_bms(&battery);
    amr_bms_motion_guard_update(now);
    CHECK(amr_safety_update(active)==AMR_OK);
    CHECK(amr_startup_update(&in)==AMR_OK);
    amr_startup_read(&view);
}
static void setup(bool manual,bool readonly,bool key_enabled)
{
    const amr_startup_config_t cfg={.readonly=readonly,.in03_enabled=key_enabled,
        .require_manual_boot=manual,.timing={100000,1500000,100000,3000000,50000,1000000}};
    memset(&in,0,sizeof(in));memset(active,0,sizeof(active));memset(&battery,0,sizeof(battery));
    now=1000000;
    amr_safety_init();state_snapshot_init();amr_host_link_init();amr_safety_channel_init();
    amr_host_link_set_online(true);amr_bms_motion_guard_init(true);
    CHECK(amr_startup_init(&cfg)==AMR_OK);
    in.config_valid=in.system_healthy=in.io_valid=in.drives_valid=in.drives_healthy=true;
    in.hold_valid=in.stationary=in.zero_targets=in.holding=true;
    in.bms_valid=in.bms_online=in.agent_online=in.time_synced=true;in.session_id=1;
    in.soc_permille=500;in.remote_references_valid=true;
    battery.online=battery.data_valid=battery.have_sample=battery.have_monitor=true;
    battery.temperature_valid=battery.have_temperature=true;
    battery.sample_ttl=3000000;battery.temperature_ttl=10000000;
    tick(0);CHECK(!amr_startup_permitted(SS_P_CHASSIS,now));
    tick(50000);
}
static void key(void)
{
    in.reset_pressed=true;tick(10000);tick(50000);
    in.reset_pressed=false;tick(10000);tick(50000);
}
static void ready(void)
{CHECK(amr_startup_permitted(SS_P_CHASSIS,now));CHECK(view.decision.state==SS_READY);}
static void startup_and_disabled_key(void)
{
    setup(true,false,false);key();tick(10000);
    CHECK(!view.reset_accepted && !view.decision.permits);
    setup(true,false,true);key();CHECK(view.decision.reset_request);
    CHECK(!view.decision.permits);tick(10000);
    CHECK(view.reset_accepted==1 && view.last_reset_result==SS_RESET_ACCEPTED);
    CHECK(!view.decision.permits);tick(10000);ready();
    state_snapshot_t state;state_snapshot_read(&state);
    CHECK(state.fsm_valid && state.fsm==FSM_READY);
    setup(false,true,true);CHECK(view.readonly && !view.decision.permits);
    CHECK(view.decision.blocks&SS_B_READONLY);
}
static void low_soc_is_report_only_and_estop_still_latches(void)
{
    setup(false,false,true);ready();
    const uint32_t old_epoch=amr_startup_action_epoch();
    cmd_chassis_t cmd={.mode=CMD_MODE_VELOCITY,.enable=true,.linear=50};
    CHECK(cmd_snapshot_write_chassis(&cmd,1,now,1000000)==AMR_OK);
    const uint16_t values[]={51,50,49,1,0,500};
    for(unsigned i=0;i<sizeof(values)/sizeof(values[0]);i++){
        in.soc_permille=values[i];tick(10000);ready();
        CHECK(amr_safety_motion_enabled() && amr_safety_faults()==0);
        CHECK(amr_startup_action_epoch()==old_epoch && !view.decision.low_battery_report);
        CHECK(!(view.decision.blocks&SS_B_LOW_SOC));
        cmd_snapshot_t snapshot;CHECK(cmd_snapshot_read_valid(&snapshot,now));
        state_bms_t reported;state_snapshot_read_bms(&reported);
        CHECK(reported.soc_permille==values[i]);
        state_safety_t safety;amr_safety_status_capture(0,0,true,now,&safety);
        CHECK(!safety.low_battery && safety.blocked_directions==0);
    }
    in.soc_permille=0;active[AMR_SSRC_ESTOP]=true;tick(10000);
    CHECK(!view.decision.permits && (amr_safety_faults()&FAULT_BIT_ESTOP));
    in.reset_ack_token=123;in.reset_ack_success=true;tick(10000);
    CHECK(!view.reset_accepted && !view.decision.permits);
    active[AMR_SSRC_ESTOP]=false;tick(10000);key();tick(10000);tick(10000);
    CHECK(view.reset_accepted==1 && amr_safety_faults()==0);ready();
}

static void interlocks_and_new_fault_race(void)
{
    setup(true,false,true);active[AMR_SSRC_ESTOP]=true;key();
    CHECK(view.last_reset_result==SS_RESET_REJECTED);
    active[AMR_SSRC_ESTOP]=false;tick(10000);
    key();CHECK(view.decision.reset_request);
    /* Trip then release between supervisor ticks: retained generation detects it. */
    active[AMR_SSRC_BUMPER_FRONT]=true;CHECK(amr_safety_update(active)==AMR_OK);
    active[AMR_SSRC_BUMPER_FRONT]=false;CHECK(amr_safety_update(active)==AMR_OK);
    tick(10000);CHECK(view.last_reset_result==SS_RESET_ABORTED);
    CHECK(view.last_reset_blocks&SS_B_RESET_RACE);
    CHECK(amr_safety_faults()&FAULT_BIT_ESTOP);
    key();tick(10000);CHECK(view.reset_accepted==1 && amr_safety_faults()==0);
    tick(10000);ready();
    in.running=true;in.stationary=false;tick(10000);
    CHECK(view.decision.state==SS_RUNNING && view.decision.permits);
    key();CHECK(view.last_reset_result==SS_RESET_REJECTED);
}
static void offline_confirmation_and_command_fence(void)
{
    setup(true,false,true);in.agent_online=in.time_synced=false;
    key();tick(10000);CHECK(view.reset_accepted==1 && !view.decision.permits);
    in.agent_online=in.time_synced=true;tick(10000);ready();
    CHECK(!amr_startup_command_allowed(SS_P_CHASSIS,now,10000));
    amr_host_motion_t msg={.seq=1,.stamp_sec=10,.stamp_nanosec=0,.valid_for_ms=200,
        .mode=1,.enable=true,.linear_mm_s=50};
    CHECK(amr_host_link_receive(&msg,now,10010000000LL)==AMR_ERR_NOT_READY);
    msg.seq=2;msg.stamp_nanosec=10000000;
    CHECK(amr_host_link_receive(&msg,now,10010000000LL)==AMR_OK);
    CHECK(!amr_startup_permitted(SS_P_CHASSIS,now+AMR_STARTUP_TTL_US));
    /* Resuming after stale supervision must invalidate old local commands. */
    tick(AMR_STARTUP_TTL_US);ready();
    cmd_snapshot_t stale;cmd_snapshot_read(&stale);CHECK(stale.validity.seq==0);
    CHECK(!amr_startup_command_allowed(SS_P_CHASSIS,now,10000));
    in.agent_online=false;tick(10000);CHECK(!view.decision.permits);
    cmd_snapshot_t c;cmd_snapshot_read(&c);CHECK(c.validity.seq==0);
    in.agent_online=true;++in.session_id;tick(10000);CHECK(!view.decision.permits);
    tick(10000);ready();CHECK(!amr_startup_command_allowed(SS_P_CHASSIS,now,10000));
}
static void gpio_button_and_invalid_sample(void)
{
    setup(true,false,true);
    for(unsigned n=0;n<80;n++){
        CHECK(amr_safety_channel_step(0x37u)==AMR_OK); /* IN03 low, IN13 low */
        in.reset_pressed=amr_safety_channel_di(AMR_DI_IN03);tick(1000);
    }
    CHECK(!view.reset_accepted);
    for(unsigned n=0;n<80;n++){
        CHECK(amr_safety_channel_step(0x3fu)==AMR_OK);
        in.reset_pressed=amr_safety_channel_di(AMR_DI_IN03);tick(1000);
    }
    CHECK(view.reset_accepted==1);
    setup(true,false,true);in.reset_pressed=true;tick(10000);tick(50000);
    in.io_valid=false;tick(10000);in.io_valid=true;
    in.reset_pressed=false;tick(10000);tick(50000);CHECK(!view.reset_accepted);
}
static void exact_threshold_and_long_uptime(void)
{
    setup(false,false,true);in.soc_permille=51;tick(10000);ready();
    in.soc_permille=1001;tick(10000);CHECK(view.decision.permits);
    CHECK(!(amr_safety_faults()&FAULT_BIT_BMS_LOW_SOC));
    setup(false,false,true);
    for(unsigned n=0;n<900000;n++){
        tick(10000);ready();
        if(n>100u){CHECK(amr_startup_command_allowed(SS_P_CHASSIS,now,199000));}
    }
}
static amr_motor_status_t lift_motor,rotate_motor;
static lift_runtime_status_t lift_runtime;
static rotate_runtime_status_t rotate_runtime;
static state_safety_t safety_sample;
static void actuator_tick(void)
{
    tick(10000);
    lift_motor.last_alive=lift_motor.last_fb=lift_motor.last_sw=lift_motor.last_target_cmd=now;
    rotate_motor.last_alive=rotate_motor.last_fb=rotate_motor.last_sw=rotate_motor.last_target_cmd=now;
    amr_safety_status_capture(0,0,true,now,&safety_sample);
    amr_lift_runtime_step(&lift_motor,&safety_sample,amr_safety_motion_enabled(),
        true,true,NULL,now,&lift_runtime);
    amr_rotate_runtime_step(&rotate_motor,&safety_sample,&battery,
        amr_safety_motion_enabled(),true,true,now,&rotate_runtime);
}
static void actuator_setup(void)
{
    setup(false,false,true);
    lift_motor=(amr_motor_status_t){.state=AMR_MOTOR_ST_READY,.online=true,
        .sw_seen=true,.fb_seen=true,.target_cmd_seen=true,.status_word=0x5637,
        .mode_actual=3};
    rotate_motor=lift_motor;
    CHECK(amr_lift_runtime_init(&amr_lift_config,1,now)==AMR_OK);
    rotate_runtime_config_t rotate=amr_rotate_config;
    rotate.motion_enabled=true;rotate.auto_home=false;
    CHECK(amr_rotate_runtime_init(&rotate,1,now)==AMR_OK);
    amr_lift_runtime_set_online(true);amr_rotate_runtime_set_online(true);
    for(unsigned n=0;n<610;n++){actuator_tick();}
    CHECK(lift_runtime.feedback.holding_verified && rotate_runtime.feedback.holding_verified);
}
static void actual_runtime_low_soc_keeps_goals_but_estop_aborts(void)
{
    actuator_setup();
    mechanism_action_request_t home={.op=MECHANISM_HOME,.action_id=1,.boot_generation=1,
        .speed_limit=1000,.accepted_at=now,.timeout_us=120000000};
    CHECK(amr_lift_runtime_enqueue(&home)==AMR_OK);
    home.speed_limit=5000000;CHECK(amr_rotate_runtime_enqueue(&home)==AMR_OK);
    in.soc_permille=50;actuator_tick();
    CHECK(lift_runtime.action.action_id==1 && rotate_runtime.action.action_id==1);
    CHECK(lift_runtime.drive_target!=0 && rotate_runtime.drive_target!=0);
    in.soc_permille=0;
    for(unsigned i=0;i<10;i++){
        actuator_tick();
        CHECK(lift_runtime.drive_target!=0 && rotate_runtime.drive_target!=0);
        CHECK(lift_runtime.action.result==MECHANISM_ACCEPTED && rotate_runtime.action.result==MECHANISM_ACCEPTED);
    }
    active[AMR_SSRC_ESTOP]=true;actuator_tick();
    CHECK(lift_runtime.drive_target==0 && rotate_runtime.drive_target==0);
    CHECK(lift_runtime.action.reason==MECHANISM_REASON_SAFETY);
    CHECK(rotate_runtime.action.reason==MECHANISM_REASON_SAFETY);
    active[AMR_SSRC_ESTOP]=false;
    for(unsigned n=0;n<610;n++){actuator_tick();}
    in.remote_references_valid=false;
    const uint32_t epoch=amr_startup_recovery_epoch();
    key();tick(10000);
    CHECK(view.reset_accepted==1 && view.decision.permits==0);
    for(unsigned n=0;n<610;n++){actuator_tick();}
    CHECK(amr_startup_recovery_epoch()==epoch);
    CHECK(lift_runtime.drive_target==0 && rotate_runtime.drive_target==0);
}

static void referenced_fault_without_global_latch(void)
{
    setup(false,false,true);ready();
    CHECK(amr_safety_faults()==0);
    in.mechanism_recovery_required=true;tick(10000);
    CHECK(!view.decision.permits && (view.decision.blocks&SS_B_MANUAL));
    const uint32_t epoch=amr_startup_recovery_epoch();
    key();CHECK(view.decision.reset_request);tick(10000);
    CHECK(view.reset_accepted==1 && amr_startup_recovery_epoch()==epoch);
    /* Old failure observation can overlap reset acknowledgement one tick;
     * it must not immediately re-latch after fault acknowledgement. */
    tick(10000);ready();
    in.mechanism_recovery_generation++;tick(10000);
    CHECK(!view.decision.permits && (view.decision.blocks&SS_B_MANUAL));
    key();tick(10000);tick(10000);ready();
    in.mechanism_recovery_required=false;tick(10000);ready();
    in.mechanism_recovery_required=true;tick(10000);
    CHECK(!view.decision.permits && (view.decision.blocks&SS_B_MANUAL));
}
static void charging_pause_is_not_a_safety_override(void)
{
    setup(false,false,true);ready();
    CHECK(!amr_startup_charging_pause_only(now));
    in.charging=true;tick(10000);
    CHECK(view.decision.state==SS_CHARGING && view.decision.permits==SS_P_CHASSIS);
    CHECK(amr_startup_charging_pause_only(now));
    CHECK(!amr_startup_charging_pause_only(now+AMR_STARTUP_TTL_US));
    in.agent_online=false;tick(10000);CHECK(amr_startup_charging_pause_only(now));
    in.drives_healthy=false;tick(10000);CHECK(!amr_startup_charging_pause_only(now));
    in.drives_healthy=true;tick(10000);CHECK(amr_startup_charging_pause_only(now));
    active[AMR_SSRC_ESTOP]=true;tick(10000);
    CHECK(!amr_startup_charging_pause_only(now));
}
static void remote_reset_transaction(void)
{
    setup(true,false,true);in.remote_references_valid=true;
    const uint32_t recovery=view.recovery_epoch;
    const uint32_t walk_epoch=amr_startup_walk_recovery_epoch();
    CHECK(amr_startup_request_remote_reset(now)==AMR_OK);
    CHECK(amr_startup_request_remote_reset(now)==AMR_ERR_BUSY);
    tick(10000);CHECK(view.remote_reset_result==SS_RESET_PENDING);
    tick(10000);CHECK(view.remote_reset_result==SS_RESET_ACCEPTED);
    CHECK(view.remote_reset_accepted==1 && view.recovery_epoch==recovery);
    CHECK(view.reset_accepted-view.remote_reset_accepted==0); /* not an OTA local confirmation */
    CHECK(amr_startup_walk_recovery_epoch()!=walk_epoch);
    tick(10000);ready();
    CHECK(amr_startup_request_remote_reset(now)==AMR_OK);
    tick(10000);CHECK(view.remote_reset_result==SS_RESET_REJECTED);
    CHECK(view.remote_reset_blocks&SS_B_RESET_NOT_NEEDED);
    setup(true,false,true);in.remote_references_valid=false;
    CHECK(amr_startup_request_remote_reset(now)==AMR_OK);
    tick(10000);CHECK(view.remote_reset_result==SS_RESET_REJECTED);
    CHECK(view.remote_reset_blocks&SS_B_REFERENCE);
    CHECK(view.remote_reset_accepted==0 && view.decision.permits==0);
    in.remote_references_valid=true;in.stationary=false;
    CHECK(amr_startup_request_remote_reset(now)==AMR_OK);
    tick(10000);CHECK(view.remote_reset_blocks&SS_B_STOP_PROOF);
    in.stationary=true;active[AMR_SSRC_ESTOP]=true;
    CHECK(amr_startup_request_remote_reset(now)==AMR_OK);
    tick(10000);CHECK(view.remote_reset_result==SS_RESET_REJECTED);
    active[AMR_SSRC_ESTOP]=false;tick(10000);
    CHECK(amr_startup_request_remote_reset(now)==AMR_OK);tick(10000);
    CHECK(view.remote_reset_result==SS_RESET_PENDING);
    in.remote_references_valid=false;tick(10000);
    CHECK(view.remote_reset_result==SS_RESET_ABORTED && view.reset_accepted==0);
    in.remote_references_valid=true;
    CHECK(amr_startup_request_remote_reset(now)==AMR_OK);
    amr_startup_cancel_remote_reset();tick(10000);
    CHECK(view.remote_reset_result==SS_RESET_ABORTED && view.reset_accepted==0);
    setup(true,true,true);CHECK(amr_startup_request_remote_reset(now)==AMR_ERR_NOT_READY);
}
int main(void)
{
    setup(true,false,true);
    in.maintenance_active=true;tick(10000);key();tick(10000);
    CHECK(view.reset_accepted==0 && view.decision.permits==0);
    CHECK(view.decision.blocks&SS_B_MAINTENANCE);
    CHECK(amr_startup_request_remote_reset(now)==AMR_ERR_NOT_READY);
    in.reset_pressed=true;tick(60000);
    in.maintenance_active=false;in.maintenance_recovery_required=true;tick(10000);
    CHECK(view.decision.permits==0);
    CHECK(amr_startup_request_remote_reset(now)==AMR_ERR_NOT_READY);
    in.reset_pressed=false;tick(10000);tick(50000);CHECK(view.reset_accepted==0);
    const uint32_t home_epoch=amr_startup_recovery_epoch();
    in.remote_references_valid=false;
    key();tick(10000);
    CHECK(view.reset_accepted==1 && view.decision.permits==0);
    CHECK(view.reset_accepted-view.remote_reset_accepted==1);
    CHECK(view.decision.blocks&SS_B_MANUAL);
    CHECK(amr_startup_recovery_epoch()==home_epoch);
    in.remote_references_valid=true;
    key();tick(10000);CHECK(view.reset_accepted==2);
    CHECK(view.reset_accepted-view.remote_reset_accepted==2);
    CHECK(amr_startup_recovery_epoch()==home_epoch); /* local confirmation is not HOME */
    in.maintenance_recovery_required=false;tick(10000);ready();
    remote_reset_transaction();
    charging_pause_is_not_a_safety_override();
    startup_and_disabled_key();low_soc_is_report_only_and_estop_still_latches();
    interlocks_and_new_fault_race();offline_confirmation_and_command_fence();
    gpio_button_and_invalid_sample();exact_threshold_and_long_uptime();
    actual_runtime_low_soc_keeps_goals_but_estop_aborts();
    referenced_fault_without_global_latch();
    extern int amr_test_critical_depth;
    CHECK(amr_test_critical_depth==0);
    printf("PASS: startup integration, %u assertions\n",checks);return 0;
}
