#include "ota_maintenance.h"
#include <assert.h>
#include <stdio.h>

static amr_ota_maintenance_t m;
static amr_ota_maintenance_input_t in;
static void observe(uint32_t dt)
{in.now_ms+=dt;amr_ota_maintenance_observe(&m,&in);}
static void setup(uint32_t start)
{
    amr_ota_maintenance_init(&m);
    in=(amr_ota_maintenance_input_t){.now_ms=start,.fresh=true,.physical_estop=true,
        .stationary=true,.holding=true,.zero_targets=true,.charging_known=true,
        .confirmed_application=true,.local_recovery_epoch=5};
    observe(0);
}
static void stable(void){for(unsigned i=0;i<100;i++)observe(10);}
int main(void)
{
    setup(0);assert(amr_ota_maintenance_enter(&m,42,0)&AMR_MAINT_B_STABLE);
    stable();assert(amr_ota_maintenance_enter(&m,42,in.now_ms)==0);
    assert(m.state==AMR_MAINT_ACTIVE&&m.owner_session==42);
    uint32_t epoch=m.epoch;
    assert(!amr_ota_maintenance_enter(&m,42,in.now_ms)&&m.epoch==epoch);
    assert(amr_ota_maintenance_enter(&m,43,in.now_ms)&AMR_MAINT_B_OWNER);
    assert(!amr_ota_maintenance_begin_io(&m,43,in.now_ms));
    assert(amr_ota_maintenance_begin_io(&m,42,in.now_ms));
    assert(amr_ota_maintenance_exit(&m,42,in.now_ms,true)&AMR_MAINT_B_BUSY);
    assert(!amr_ota_maintenance_write_allowed(&m,in.now_ms+30));
    amr_ota_maintenance_end_io(&m,true);
    assert(amr_ota_maintenance_exit(&m,42,in.now_ms,false)&AMR_MAINT_B_PERSISTENT);
    assert(!amr_ota_maintenance_exit(&m,42,in.now_ms,true));
    assert(m.state==AMR_MAINT_RECOVERY&&!m.owner_session);
    observe(10);assert(m.state==AMR_MAINT_RECOVERY);
    in.local_recovery_epoch++;observe(10);assert(m.state==AMR_MAINT_NORMAL);

    setup(UINT32_MAX-500);stable();assert(!amr_ota_maintenance_enter(&m,9,in.now_ms));
    amr_ota_maintenance_lost(&m,10);assert(m.state==AMR_MAINT_ACTIVE);
    amr_ota_maintenance_lost(&m,9);assert(m.state==AMR_MAINT_FAULT);
    stable();assert(!amr_ota_maintenance_write_allowed(&m,in.now_ms));
    assert(amr_ota_maintenance_enter(&m,9,in.now_ms));
    assert(!amr_ota_maintenance_exit(&m,9,in.now_ms,true));
    /* Explicit ENTER from recovery can retry an upload without moving/re-HOME;
     * completion still requires a later hardware local confirmation. */
    assert(!amr_ota_maintenance_enter(&m,10,in.now_ms));
    assert(amr_ota_maintenance_begin_io(&m,10,in.now_ms));
    amr_ota_maintenance_end_io(&m,false);assert(m.state==AMR_MAINT_FAULT);
    assert(m.reason&AMR_MAINT_B_IO);

    for(unsigned bit=0;bit<8;bit++){
        setup(100);stable();assert(!amr_ota_maintenance_enter(&m,7,in.now_ms));
        switch(bit){case 0:in.fresh=false;break;case 1:in.physical_estop=false;break;
        case 2:in.stationary=false;break;case 3:in.holding=false;break;
        case 4:in.zero_targets=false;break;case 5:in.charging_known=false;break;
        case 6:in.charging=true;break;default:in.confirmed_application=false;break;}
        observe(10);assert(m.state==AMR_MAINT_FAULT);
        assert(!amr_ota_maintenance_write_allowed(&m,in.now_ms));
        assert(amr_ota_maintenance_exit(&m,7,in.now_ms,true));
    }
    setup(0);stable();observe(101);assert(!m.eligible); /* scheduling gap restarts qualification */
    /* First cause survives later accumulated IO/link failures, restored inputs,
     * explicit EXIT and a new upload. No stale fault is copied into admission. */
    setup(100);stable();assert(!m.first_fault.valid);
    assert(!amr_ota_maintenance_enter(&m,71,in.now_ms));
    in.fresh=false;in.stationary=false;observe(10);
    assert(m.first_fault.valid&&m.first_fault.source==AMR_MAINT_FAULT_OBSERVE);
    assert(m.first_fault.reason==(AMR_MAINT_B_STALE|AMR_MAINT_B_STATIONARY));
    assert(m.first_fault.owner_session==71&&!m.first_fault.input.fresh);
    uint32_t first_stamp=m.first_fault.input.now_ms,first_epoch=m.first_fault.epoch;
    amr_ota_maintenance_end_io(&m,false);amr_ota_maintenance_lost(&m,71);
    in.fresh=true;in.stationary=true;observe(10);stable();
    assert(!amr_ota_maintenance_exit(&m,71,in.now_ms,true));
    assert(!amr_ota_maintenance_enter(&m,72,in.now_ms));
    amr_ota_maintenance_end_io(&m,false);
    assert(m.first_fault.source==AMR_MAINT_FAULT_OBSERVE&&m.first_fault.owner_session==71);
    assert(m.first_fault.input.now_ms==first_stamp&&m.first_fault.epoch==first_epoch);
    setup(UINT32_MAX-500);stable();assert(!amr_ota_maintenance_enter(&m,73,in.now_ms));
    amr_ota_maintenance_lost(&m,74);assert(!m.first_fault.valid);
    amr_ota_maintenance_lost(&m,73);
    assert(m.first_fault.source==AMR_MAINT_FAULT_LINK&&m.first_fault.reason==AMR_MAINT_B_LINK);
    setup(0);stable();assert(!amr_ota_maintenance_enter(&m,75,in.now_ms));
    amr_ota_maintenance_end_io(&m,false);
    assert(m.first_fault.source==AMR_MAINT_FAULT_IO&&m.first_fault.reason==AMR_MAINT_B_IO);
    assert(m.first_fault.input.now_ms==in.now_ms);
    puts("ota_maintenance: owner/stale/charging/holding/fault/link/busy/IN03/wrap PASS");return 0;
}
