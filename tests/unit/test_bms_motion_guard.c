#include "amr_test.h"
#include "bms_motion_guard.h"
#include "bms_status.h"
#include "cmd_snapshot.h"
#include "host_link.h"
#include "safety_status.h"
#include "safety_supervisor.h"
#include "state_snapshot.h"
#include <string.h>
static void monitor(amr_time_us_t now,bool online)
{
    bms_client_status_t v={0};bms_client_config_t c;state_bms_t s;
    amr_bms_client_defaults(&c);v.online=online;v.have_base=true;v.base_stamp=now;
    amr_bms_status_snapshot(&v,&c,&s);state_snapshot_set_bms(&s);
}
void test_bms_motion_guard(void)
{
    bool inputs[AMR_SSRC_COUNT]={false};state_safety_t safety;cmd_snapshot_t cmd;
    amr_host_motion_t msg={.seq=1,.stamp_sec=1,.valid_for_ms=200,.linear_mm_s=50,.mode=1,.enable=true};
    amr_safety_init();state_snapshot_init();amr_host_link_init();amr_host_link_set_online(true);
    amr_bms_motion_guard_init(true);TEST_EQ(amr_safety_update(inputs),AMR_OK);
    TEST_BEGIN("No BMS at startup is telemetry only; commands remain admissible");
    amr_bms_motion_guard_update(0);TEST_CHECK(amr_safety_motion_enabled());
    TEST_EQ(amr_host_link_receive(&msg,0,1000000000LL),AMR_OK);
    amr_safety_status_capture(0,0,true,0,&safety);
    TEST_CHECK(safety.bms_offline && safety.blocked_directions==0);
    TEST_EQ(amr_safety_faults(),0);
    monitor(0,true);amr_bms_motion_guard_update(0);
    amr_safety_status_capture(0,0,true,0,&safety);TEST_CHECK(!safety.bms_offline);
    TEST_BEGIN("Freshness expiry reports offline without invalidating a live command");
    msg.seq=2;TEST_EQ(amr_host_link_receive(&msg,2999900,1000000000LL),AMR_OK);
    const uint32_t generation=amr_safety_fault_generation();
    amr_bms_motion_guard_update(3000000);
    TEST_CHECK(cmd_snapshot_read_valid(&cmd,3000000));TEST_EQ(cmd.rx_seq,2);
    TEST_CHECK(amr_safety_motion_enabled());TEST_EQ(amr_safety_faults(),0);
    TEST_EQ(amr_safety_fault_generation(),generation);
    amr_safety_status_capture(0,0,true,3000000,&safety);
    TEST_CHECK(safety.bms_offline && safety.blocked_directions==0);
    TEST_BEGIN("BMS recovery is automatic, with no IN03 or command replay");
    monitor(3001000,true);amr_bms_motion_guard_update(3001000);
    amr_safety_status_capture(0,0,true,3001000,&safety);TEST_CHECK(!safety.bms_offline);
    TEST_CHECK(cmd_snapshot_read_valid(&cmd,3001000));TEST_EQ(cmd.rx_seq,2);
    TEST_BEGIN("Explicit loss still permits new commands; ESTOP remains authoritative");
    monitor(3002000,false);amr_bms_motion_guard_update(3002000);
    msg.seq=3;TEST_EQ(amr_host_link_receive(&msg,3002000,1000000000LL),AMR_OK);
    inputs[AMR_SSRC_ESTOP]=true;TEST_EQ(amr_safety_update(inputs),AMR_OK);
    TEST_CHECK(!amr_safety_motion_enabled());TEST_CHECK(amr_safety_faults()&FAULT_BIT_ESTOP);
    monitor(3003000,true);amr_bms_motion_guard_update(3003000);
    TEST_CHECK(!amr_safety_motion_enabled());
}
