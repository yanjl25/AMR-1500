#include "mechanism_topics.h"
#include "velocity_topics.h"
#include "startup_supervisor.h"
#include "safety_supervisor.h"
#include "state_snapshot.h"
#include "bms_motion_guard.h"
#include "bms_status.h"
#include "cmd_snapshot.h"
#include "../../config/lift_vehicle_config.h"
#include "../../config/rotate_config.h"
#include "../../config/startup_boot_config.h"
#include <assert.h>
#include <stdio.h>
static uint32_t now=1000000;
static amr_motor_status_t motors[2];
static int64_t fractions[2];
static lift_runtime_status_t lift;
static rotate_runtime_status_t rotate;
static state_bms_t battery;
static mechanism_boot_t boot;
static bool key_pressed;
static bool clock_synced=true;
static bool physical_estop;
static void tick(void)
{
    now+=10000;
    for(unsigned i=0;i<2;i++){
        const int32_t target=i==0?lift.drive_target:rotate.drive_target;
        const int64_t numerator=(int64_t)target*65536*10000+fractions[i];
        const int64_t denominator=INT64_C(60)*17942*1000000;
        motors[i].position_inc+=(int32_t)(numerator/denominator);fractions[i]=numerator%denominator;
        motors[i].velocity=motors[i].target_cmd=target;
        motors[i].last_fb=motors[i].last_sw=motors[i].last_alive=motors[i].last_target_cmd=now;
    }
    const bool lower=motors[0].position_inc>=0,upper=motors[0].position_inc<=-892364;
    int64_t rotary=(-(int64_t)motors[1].position_inc)%2312536;
    if(rotary<0){rotary+=2312536;}
    const bool zero=rotary>=40000 && rotary<=60000;
    bool active[AMR_SSRC_COUNT]={0};active[AMR_SSRC_LIMIT_LIFT_UP]=upper;active[AMR_SSRC_LIMIT_LIFT_DOWN]=lower;
    active[AMR_SSRC_ESTOP]=physical_estop;
    assert(amr_safety_update(active)==AMR_OK);
    state_safety_t safety={.sampled=true,.io_valid=true,.stamp=now,
        .estop=physical_estop,
        .di_bits=(upper?1:0)|(lower?2:0)|(zero?4:0)};
    state_snapshot_set_safety(&safety);
    battery.sample_stamp=battery.monitor_stamp=battery.temperature_stamp=now;
    state_snapshot_set_bms(&battery);amr_bms_motion_guard_update(now);
    ss_input_t in={.now_us=now,.config_valid=true,.system_healthy=true,
        .io_valid=true,.io_stamp_us=now,.reset_pressed=key_pressed,
        .drives_valid=true,.drives_healthy=true,.drive_stamp_us=now,
        .hold_valid=lift.feedback.position_valid && rotate.feedback.position_valid,
        .stationary=lift.feedback.stopped_confirmed && rotate.feedback.stopped_confirmed,
        .zero_targets=lift.drive_target==0 && rotate.drive_target==0,
        .holding=lift.feedback.holding_verified && rotate.feedback.holding_verified,.hold_stamp_us=now,
        .bms_valid=battery.data_valid,.bms_online=battery.online,.bms_stamp_us=now,.soc_permille=battery.soc_permille,
        .charging=amr_bms_charging_inhibit(&battery,now),
        .agent_online=lift.online && rotate.online,
        .remote_references_valid=lift.action.homed && rotate.action.homed &&
            lift.action.position_valid && rotate.action.position_valid &&
            lift.feedback.position_valid && rotate.feedback.position_valid && !lift.output_fault && !rotate.output_fault,
        .local_home_enabled=true,
        .time_synced=amr_startup_remote_clock_gate(true,clock_synced),.session_id=lift.session_generation,
        .lift_homed=lift.action.homed,.lift_position_valid=lift.action.position_valid,
        .rotate_homed=rotate.action.homed,.rotate_position_valid=rotate.action.position_valid,
        .running=lift.drive_target!=0 || rotate.drive_target!=0 ||
            lift.action.result==MECHANISM_ACCEPTED || rotate.action.result==MECHANISM_ACCEPTED,
        .mechanism_recovery_required=boot.phase==MB_FAULT || boot.waiting_reset || lift.output_fault || rotate.output_fault,
        .mechanism_recovery_generation=boot.request_id};
    assert(amr_startup_update(&in)==AMR_OK);
    amr_mechanism_topics_tick(now);
    const bool allowed=amr_safety_motion_enabled() && amr_mechanism_topics_local_allowed();
    amr_lift_runtime_step(&motors[0],&safety,allowed,!upper,!lower,NULL,now,&lift);
    amr_rotate_runtime_step(&motors[1],&safety,&battery,allowed,true,true,now,&rotate);
    amr_lift_runtime_report_output(lift.drive_target,AMR_OK);
    amr_rotate_runtime_report_output(rotate.drive_target,AMR_OK);
    amr_mechanism_topics_read(&boot);
}
static void until_ready(void)
{
    for(unsigned i=0;i<14000 && boot.phase!=MB_READY;i++){
        tick();
        if(boot.phase==MB_FAULT){fprintf(stderr,"boot failure %u; lift=%d/%d/%d rot=%d/%d/%d now=%lu\n",
            boot.reason,lift.action.phase,lift.action.result,lift.action.reason,
            rotate.action.phase,rotate.action.result,rotate.action.reason,(unsigned long)now);}
        assert(boot.phase!=MB_FAULT);
        if(boot.phase==MB_HOME_LIFT){assert(rotate.drive_target==0);}
        if(i%10==0 && boot.phase!=MB_READY){
            const amr_mechanism_input_t external={.lift_velocity=.01,.rotate_velocity=1};
            const amr_twist_input_t external_twist={.linear={.1,0,0}};
            assert(amr_velocity_topics_mechanism(&external,now)==AMR_ERR_NOT_READY);
            assert(amr_velocity_topics_twist(&external_twist,now)==AMR_ERR_NOT_READY);
        }
    }
    assert(boot.phase==MB_READY && lift.action.homed && rotate.action.homed);
}
static void confirm(void)
{
    for(unsigned i=0;i<100;i++){tick();}
    key_pressed=true;for(unsigned i=0;i<10;i++){tick();}
    key_pressed=false;for(unsigned i=0;i<10;i++){tick();}
}
static void charge_cycle(unsigned ticks)
{
    const uint32_t request=boot.request_id;
    amr_mechanism_fault_snapshot_t fault_before;
    const bool had_fault=amr_mechanism_topics_fault_read(&fault_before);
    amr_startup_status_t before,after;amr_startup_read(&before);
    battery.charging=true;battery.pack_ma=-9000;
    for(unsigned i=0;i<ticks;i++){
        tick();
        assert(boot.phase==MB_READY && lift.action.homed && rotate.action.homed);
        assert(lift.action.position_valid && rotate.action.position_valid);
        assert(lift.drive_target==0 && rotate.drive_target==0);
        const amr_mechanism_input_t blocked={.lift_velocity=.01,.rotate_velocity=.5};
        const double directions[4][2]={{.05,0},{-.05,0},{0,.1},{0,-.1}};
        const amr_twist_input_t allowed_twist={.linear={directions[i%4][0],0,0},
            .angular={0,0,directions[i%4][1]}};
        assert(amr_velocity_topics_mechanism(&blocked,now)==AMR_ERR_NOT_READY);
        assert(amr_velocity_topics_twist(&allowed_twist,now)==AMR_OK);
        cmd_snapshot_t actual;assert(cmd_snapshot_read_valid(&actual,now));
        assert(actual.chassis.linear==(int32_t)(directions[i%4][0]*1000));
        assert(actual.chassis.angular==(int32_t)(directions[i%4][1]*1000));
        tick(); /* A subsequent mechanism tick must not discard the chassis. */
        assert(cmd_snapshot_read_valid(&actual,now));
    }
    amr_startup_read(&after);
    assert(after.decision.state==SS_CHARGING && after.decision.permits==SS_P_CHASSIS);
    assert(after.decision.blocks==SS_B_CHARGING);
    assert(after.recovery_epoch==before.recovery_epoch);
    battery.charging=false;battery.pack_ma=700;
    for(unsigned i=0;i<100;i++){
        tick();assert(lift.drive_target==0 && rotate.drive_target==0);
        assert(boot.phase==MB_READY && boot.request_id==request);
        assert(lift.action.homed && rotate.action.homed);
    }
    amr_startup_read(&after);
    assert(after.decision.state==SS_READY && after.decision.blocks==0);
    /* Chassis goals retain their normal receive timeout across unplugging. */
    for(unsigned i=0;i<90;i++){tick();}
    cmd_snapshot_t old;assert(!cmd_snapshot_read_valid(&old,now));
    amr_mechanism_fault_snapshot_t fault;
    assert(amr_mechanism_topics_fault_read(&fault)==had_fault);
    if(had_fault){assert(fault.events==fault_before.events && fault.stamp_us==fault_before.stamp_us);}
}
int main(void)
{
    amr_safety_init();state_snapshot_init();cmd_snapshot_init();amr_velocity_topics_init();
    amr_bms_motion_guard_init(true);
    const amr_startup_config_t cfg={.in03_enabled=true,.timing={100000,1500000,100000,3000000,20000,1000000}};
    assert(amr_startup_init(&cfg)==AMR_OK);
    assert(amr_lift_runtime_init(&amr_lift_config,1,now)==AMR_OK);
    assert(amr_rotate_runtime_init(&amr_rotate_config,1,now)==AMR_OK);
    for(unsigned i=0;i<2;i++){
        motors[i]=(amr_motor_status_t){.online=true,.state=AMR_MOTOR_ST_READY,.mode_actual=3,
            .sw_seen=true,.fb_seen=true,.target_cmd_seen=true,.status_word=0x5637};
    }
    motors[0].position_inc=-150000;
    battery=(state_bms_t){.online=false,.data_valid=false,.have_sample=true,.have_monitor=true,
        .have_temperature=true,.temperature_valid=true,.sample_ttl=3000000,.temperature_ttl=10000000,.soc_permille=0};
    /* Local HOME starts before the very first Agent connection. */
    for(unsigned i=0;i<100;i++){tick();}
    assert(boot.phase==MB_HOME_LIFT);
    assert(!lift.online && !rotate.online && lift.drive_target!=0);
    amr_velocity_topics_set_online(true);amr_lift_runtime_set_online(true);amr_rotate_runtime_set_online(true);
    for(unsigned i=0;i<100;i++){tick();assert(boot.phase==MB_HOME_LIFT);}
    amr_velocity_topics_set_online(false);amr_lift_runtime_set_online(false);amr_rotate_runtime_set_online(false);
    for(unsigned i=0;i<100;i++){tick();}
    assert(boot.phase==MB_HOME_LIFT && !boot.waiting_reset && lift.drive_target!=0);
    until_ready();
    amr_startup_status_t offline;amr_startup_read(&offline);
    assert((offline.decision.permits & (SS_P_CHASSIS|SS_P_LIFT_POSITION|SS_P_ROTATE_POSITION))==0);
    amr_velocity_topics_set_online(true);amr_lift_runtime_set_online(true);amr_rotate_runtime_set_online(true);
    for(unsigned i=0;i<100;i++){tick();assert(lift.drive_target==0 && rotate.drive_target==0);}
    assert(boot.phase==MB_READY && !boot.waiting_reset);
    /* Initial HOME above already rejects external commands. */
    const amr_mechanism_input_t command={.lift_velocity=.01,.rotate_velocity=.5};
    battery.online=battery.data_valid=true;
    /* 10Hz velocity refresh; transient ROS clock sync failure must not
     * invalidate either physical reference or the local velocity gate. */
    clock_synced=false;
    for(unsigned i=0;i<120;i++){
        battery.soc_permille=i<40?50:i<80?1:0;
        if(i%10==0){assert(amr_velocity_topics_mechanism(&command,now)==AMR_OK);}
        tick();
    }
    assert(boot.phase==MB_READY && lift.action.homed && rotate.action.homed);
    clock_synced=true;
    assert(lift.drive_target!=0 && rotate.drive_target!=0);
    /* Short pause (< command TTL) proves old motion is discarded, not merely
     * expired; long charging and repeated plugs preserve references too. */
    charge_cycle(5u);
    for(unsigned i=0;i<30;i++){
        if(i%10==0){assert(amr_velocity_topics_mechanism(&command,now)==AMR_OK);}
        tick();
    }
    assert(lift.drive_target!=0 && rotate.drive_target!=0);
    charge_cycle(1000u);
    charge_cycle(10u);
    /* A quiet RK means normal stop. Preserve references/readiness and permit
     * a later new command without IN03 or a repeated HOME. */
    const uint32_t homing_request=boot.request_id;
    amr_startup_status_t before_idle,after_idle;
    amr_velocity_channel_status_t before_channels[2],after_channels[2];
    amr_startup_read(&before_idle);amr_velocity_topics_status(now,before_channels);
    for(unsigned i=0;i<100;i++){tick();}
    amr_startup_read(&after_idle);amr_velocity_topics_status(now,after_channels);
    assert(lift.drive_target==0 && rotate.drive_target==0);
    assert(boot.phase==MB_READY && boot.request_id==homing_request);
    assert(lift.action.homed && rotate.action.homed);
    assert(lift.action.position_valid && rotate.action.position_valid);
    assert(after_idle.recovery_epoch==before_idle.recovery_epoch);
    assert(after_idle.decision.permits==before_idle.decision.permits);
    assert(!after_channels[0].timed_out && !after_channels[1].timed_out);
    assert(after_channels[1].rejected==before_channels[1].rejected);
    const amr_mechanism_input_t rotate_only={.rotate_velocity=.5};
    for(unsigned i=0;i<60;i++){
        if(i%10==0){assert(amr_velocity_topics_mechanism(&rotate_only,now)==AMR_OK);}
        tick();
    }
    assert(lift.drive_target==0 && rotate.drive_target!=0);
    const amr_twist_input_t twist={.linear={.05,0,0}};
    for(unsigned i=0;i<40;i++){
        if(i%10==0){assert(amr_velocity_topics_twist(&twist,now)==AMR_OK);}
        tick();
    }
    assert(lift.drive_target==0 && rotate.drive_target==0);
    cmd_snapshot_t chassis;assert(cmd_snapshot_read_valid(&chassis,now));
    assert(boot.phase==MB_READY); /* Quiet axes stop while chassis refreshes. */
    const amr_mechanism_input_t zero={0};
    assert(amr_velocity_topics_mechanism(&zero,now)==AMR_OK);
    for(unsigned i=0;i<100;i++){tick();}
    assert(lift.drive_target==0 && rotate.drive_target==0);
    const uint32_t attempt=boot.request_id;
    /* Disconnect during real simulated motion; stop, retain references, fence
     * old commands, then accept only a newly received command after re-admission. */
    for(unsigned i=0;i<30;i++){
        if(i%10==0){assert(amr_velocity_topics_mechanism(&command,now)==AMR_OK);}
        tick();
    }
    assert(lift.drive_target!=0 && rotate.drive_target!=0);
    amr_velocity_topics_set_online(false);amr_lift_runtime_set_online(false);amr_rotate_runtime_set_online(false);
    for(unsigned i=0;i<100;i++){tick();}
    assert(boot.phase==MB_READY && lift.drive_target==0 && rotate.drive_target==0);
    assert(lift.action.homed && rotate.action.homed);
    amr_velocity_topics_set_online(true);amr_lift_runtime_set_online(true);amr_rotate_runtime_set_online(true);
    for(unsigned i=0;i<100;i++){tick();}
    assert(boot.phase==MB_READY && boot.request_id==attempt && lift.drive_target==0 && rotate.drive_target==0);
    assert(lift.action.homed && rotate.action.homed && !cmd_snapshot_read_valid(&chassis,now));
    assert(amr_velocity_topics_mechanism(&command,now)==AMR_OK);
    for(unsigned i=0;i<20;i++){tick();}
    if(lift.drive_target==0 || rotate.drive_target==0){fprintf(stderr,
        "reconnect lift=%d/%d/%d h=%d v=%ld out=%ld rotate=%d/%d/%d h=%d v=%ld out=%ld boot=%d/%u\n",
        lift.action.phase,lift.action.result,lift.action.reason,lift.action.homed,
        (long)lift.action.velocity_intent,(long)lift.drive_target,
        rotate.action.phase,rotate.action.result,rotate.action.reason,rotate.action.homed,
        (long)rotate.action.velocity_intent,(long)rotate.drive_target,boot.phase,boot.reason);}
    assert(lift.drive_target!=0 && rotate.drive_target!=0);
    assert(amr_velocity_topics_mechanism(&zero,now)==AMR_OK);
    for(unsigned i=0;i<100;i++){tick();}
    amr_safety_update_bms_online(false);
    battery.online=battery.data_valid=battery.temperature_valid=false;
    for(unsigned i=0;i<100;i++){
        if(i%10==0){
            assert(amr_velocity_topics_twist(&twist,now)==AMR_OK);
            assert(amr_velocity_topics_mechanism(&rotate_only,now)==AMR_OK);
        }
        tick();
    }
    assert(boot.phase==MB_READY && rotate.drive_target!=0);
    assert(amr_safety_faults()==0 && cmd_snapshot_read_valid(&chassis,now));
    battery.online=battery.data_valid=battery.temperature_valid=true;tick();
    assert(boot.phase==MB_READY);
    amr_startup_status_t remote;
    const uint32_t before_request=boot.request_id;
    const uint32_t recovery_before=amr_startup_recovery_epoch();
    for(unsigned i=0;i<30;i++){
        if(i%10==0){assert(amr_velocity_topics_mechanism(&command,now)==AMR_OK);}
        tick();
    }
    assert(lift.drive_target!=0 && rotate.drive_target!=0);
    physical_estop=true;for(unsigned i=0;i<100;i++){tick();}
    assert(lift.drive_target==0 && rotate.drive_target==0);
    assert(lift.action.homed && rotate.action.homed);
    assert(amr_startup_request_remote_reset(now)==AMR_OK);tick();tick();
    amr_startup_read(&remote);assert(remote.remote_reset_result==SS_RESET_REJECTED);
    physical_estop=false;for(unsigned i=0;i<100;i++){tick();}
    assert(amr_startup_request_remote_reset(now)==AMR_OK);tick();tick();
    for(unsigned i=0;i<100;i++){
        tick();assert(lift.drive_target==0 && rotate.drive_target==0);
        assert(boot.request_id==before_request); /* no HOME request */
    }
    amr_startup_read(&remote);
    assert(remote.remote_reset_result==SS_RESET_ACCEPTED && remote.remote_reset_accepted==1);
    assert(amr_startup_recovery_epoch()==recovery_before && amr_safety_faults()==0);
    assert(boot.phase==MB_READY && lift.action.homed && rotate.action.homed);
    assert(!cmd_snapshot_read_valid(&chassis,now));
    assert(amr_velocity_topics_mechanism(&command,now)==AMR_OK);
    for(unsigned i=0;i<20;i++){tick();}
    assert(lift.drive_target!=0 && rotate.drive_target!=0);
    /* Software ESTOP is independent of DI and fences a recovery already pending. */
    amr_safety_soft_estop();cmd_snapshot_invalidate();
    for(unsigned i=0;i<100;i++){tick();}
    assert(lift.drive_target==0 && rotate.drive_target==0);
    assert(lift.action.homed && rotate.action.homed);
    assert(amr_velocity_topics_mechanism(&command,now)==AMR_ERR_NOT_READY);
    assert(amr_startup_request_remote_reset(now)==AMR_OK);tick();
    amr_safety_soft_estop();tick();amr_startup_read(&remote);
    assert(remote.remote_reset_result==SS_RESET_ABORTED && amr_safety_faults()==FAULT_BIT_SOFT_ESTOP);
    assert(amr_startup_request_remote_reset(now)==AMR_OK);tick();tick();
    for(unsigned i=0;i<100;i++){
        tick();assert(lift.drive_target==0 && rotate.drive_target==0);
        assert(boot.request_id==before_request);
    }
    assert(amr_safety_faults()==0 && boot.phase==MB_READY);
    assert(amr_startup_recovery_epoch()==recovery_before);
    /* IN03 also preserves both origins, discards old motion and never HOMEs. */
    amr_startup_read(&remote);
    const int64_t lift_origin=lift.action.position,rotate_origin=rotate.action.position;
    const uint32_t accepted_before=remote.reset_accepted;
    physical_estop=true;for(unsigned i=0;i<100;i++){tick();}
    confirm();amr_startup_read(&remote);
    assert(remote.reset_accepted==accepted_before); /* held ESTOP rejects IN03 */
    physical_estop=false;for(unsigned i=0;i<100;i++){tick();}
    confirm();
    for(unsigned i=0;i<100;i++){
        tick();assert(lift.drive_target==0 && rotate.drive_target==0);
        assert(boot.request_id==before_request);
    }
    amr_startup_read(&remote);
    assert(remote.reset_accepted==accepted_before+1 && amr_safety_faults()==0);
    assert(amr_startup_recovery_epoch()==recovery_before && boot.phase==MB_READY);
    assert(lift.action.homed && rotate.action.homed);
    assert(lift.action.position==lift_origin && rotate.action.position==rotate_origin);
    assert(!cmd_snapshot_read_valid(&chassis,now));
    assert(amr_velocity_topics_mechanism(&command,now)==AMR_OK);
    for(unsigned i=0;i<20;i++){tick();}
    assert(lift.drive_target!=0 && rotate.drive_target!=0);
    assert(amr_velocity_topics_mechanism(&zero,now)==AMR_OK);
    for(unsigned i=0;i<100;i++){tick();}
    /* Real output failures still require separate initialization/manual repair. */
    amr_lift_runtime_report_output(123,AMR_ERR_IO);tick();tick();
    assert(boot.phase==MB_FAULT && lift.output_fault);
    amr_mechanism_fault_snapshot_t first,again;
    /* The first snapshot may be the earlier ESTOP, and must stay unchanged. */
    assert(amr_mechanism_topics_fault_read(&first));
    const uint32_t fault_request=boot.request_id;
    confirm();amr_startup_read(&remote);
    assert(remote.reset_accepted==accepted_before+2 && remote.last_reset_result==SS_RESET_ACCEPTED);
    assert(remote.decision.permits==0 && (remote.decision.blocks&SS_B_MANUAL));
    assert(amr_startup_request_remote_reset(now)==AMR_OK);tick();tick();
    amr_startup_read(&remote);
    assert(remote.remote_reset_result==SS_RESET_REJECTED && (remote.remote_reset_blocks&SS_B_REFERENCE));
    for(unsigned i=0;i<100;i++){
        tick();assert(lift.drive_target==0 && rotate.drive_target==0);
        assert(boot.request_id==fault_request);
    }
    assert(amr_mechanism_topics_fault_read(&again));
    assert(again.stamp_us==first.stamp_us && again.init_reason==first.init_reason);
    puts("velocity_runtime_chain: initial HOME, pauses, IN03/ROS no-HOME fault recovery PASS");
    return 0;
}
