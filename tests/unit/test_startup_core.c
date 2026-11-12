#include "startup_supervisor_core.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static unsigned checks, cases;
#define CHECK(x) do { ++checks; if (!(x)) { \
    fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #x); \
    exit(1); } } while (0)
static const ss_config_t cfg = {100000, 200000, 200000, 3000000, 50000, 1000000};
typedef struct { ss_supervisor_t s; ss_input_t i; ss_output_t o; } fixture_t;

static void step(fixture_t *f)
{
    CHECK(ss_step(&f->s, &f->i, &f->o) == AMR_OK);
}
static void feed(fixture_t *f, uint32_t dt)
{
    f->i.now_us += dt;
    f->i.io_stamp_us = f->i.drive_stamp_us = f->i.hold_stamp_us =
        f->i.bms_stamp_us = f->i.now_us;
    step(f);
}
static void setup(fixture_t *f, bool unknown)
{
    memset(f, 0, sizeof(*f));
    CHECK(ss_init(&f->s, &cfg, unknown) == AMR_OK);
    f->i.config_valid = f->i.system_healthy = true;
    f->i.io_valid = f->i.drives_valid = f->i.drives_healthy = true;
    f->i.hold_valid = f->i.stationary = f->i.zero_targets = f->i.holding = true;
    f->i.bms_valid = f->i.bms_online = true;
    f->i.soc_permille = 500;
    f->i.agent_online = f->i.time_synced = true;
    f->i.session_id = 1;
    f->i.remote_references_valid = true;
    feed(f, 0);
    CHECK(f->o.state == SS_SELFTEST && f->o.permits == 0);
    feed(f, 50000); /* arm released button */
}
static void key(fixture_t *f)
{
    f->i.reset_pressed = true; feed(f, 1000); feed(f, 50000);
    f->i.reset_pressed = false; feed(f, 1000); feed(f, 50000);
}
static void ack(fixture_t *f, bool success)
{
    f->i.reset_ack_token = f->o.reset_token;
    f->i.reset_ack_success = success;
    if (success) f->i.external_latches = 0;
    feed(f, 1000);
}

static void startup_and_origins(void)
{
    fixture_t f; ++cases; setup(&f, false);
    CHECK(f.o.state == SS_READY);
    CHECK(f.o.permits == (SS_P_CHASSIS | SS_P_LIFT_HOME | SS_P_ROTATE_HOME));
    f.i.lift_homed = true; feed(&f, 10000);
    CHECK(!(f.o.permits & SS_P_LIFT_POSITION));
    f.i.lift_position_valid = true; feed(&f, 10000);
    CHECK(f.o.permits & SS_P_LIFT_POSITION);
    CHECK(!(f.o.permits & SS_P_ROTATE_POSITION));
    f.i.rotate_homed = f.i.rotate_position_valid = true; feed(&f, 10000);
    CHECK(f.o.permits == 31);
    f.i.running = true; f.i.stationary = f.i.zero_targets = false;
    feed(&f, 10000);
    CHECK(f.o.state == SS_RUNNING && f.o.permits == 31 && !f.o.stop_request);
    f.i.lift_position_valid = false; feed(&f, 10000);
    CHECK(!(f.o.permits & SS_P_LIFT_POSITION) && f.o.invalidate_commands);
}
static void empty_and_invalid(void)
{
    fixture_t f; ss_config_t bad = cfg; ++cases;
    memset(&f, 0, sizeof(f));
    CHECK(ss_init(NULL, &cfg, false) == AMR_ERR_PARAM);
    bad.bms_ttl_us = 0; CHECK(ss_init(&f.s, &bad, false) == AMR_ERR_PARAM);
    bad = cfg; bad.debounce_us = UINT32_MAX;
    CHECK(ss_init(&f.s, &bad, false) == AMR_ERR_PARAM);
    CHECK(ss_init(&f.s, &cfg, false) == AMR_OK);
    step(&f); step(&f);
    CHECK(!f.o.permits && (f.o.blocks & SS_B_CONFIG));
    CHECK(!f.o.low_battery_report); /* unknown is not zero SOC */
    setup(&f, false); f.i.soc_permille = 1001; feed(&f, 10000);
    CHECK(f.o.permits && !(f.o.blocks & SS_B_BMS));
    CHECK(!f.o.low_soc_active);
}
static void low_soc_is_report_only(void)
{
    fixture_t f; ++cases; setup(&f,false);
    const uint32_t epoch=f.o.command_epoch;
    const uint16_t values[]={51,50,49,1,0,500};
    for(unsigned n=0;n<sizeof(values)/sizeof(values[0]);n++){
        f.i.soc_permille=values[n];feed(&f,10000);
        CHECK(f.o.permits && !f.o.stop_request && f.o.maintain_hold);
        CHECK(!f.o.low_soc_active && !f.o.low_soc_latched && !f.o.low_battery_report);
        CHECK(!(f.o.blocks&SS_B_LOW_SOC) && f.o.command_epoch==epoch);
    }
    f.i.soc_permille=0;key(&f);
    CHECK(f.o.reset_result==SS_RESET_REJECTED && (f.o.reset_reject_blocks&SS_B_RESET_NOT_NEEDED));
    CHECK(f.o.permits);
}

static void bms_validity_still_required(void)
{
    fixture_t f; ++cases; setup(&f,false);
    f.i.soc_permille=0;feed(&f,10000);CHECK(f.o.permits);
    f.i.bms_valid=false;key(&f);
    CHECK(f.o.reset_result==SS_RESET_REJECTED && (f.o.reset_reject_blocks&SS_B_RESET_NOT_NEEDED));
    CHECK(f.o.permits && !f.o.low_soc_latched);
    f.i.bms_valid=true;f.i.bms_online=false;key(&f);
    CHECK(f.o.permits && !(f.o.blocks&SS_B_BMS));
    f.i.bms_online=true;feed(&f,10000);CHECK(f.o.permits);
}

static void unknown_boot_and_offline_reset(void)
{
    fixture_t f; ++cases; setup(&f, true);
    CHECK(f.o.state == SS_IDLE && (f.o.blocks & SS_B_MANUAL));
    f.i.agent_online = f.i.time_synced = false;
    key(&f); CHECK(f.o.reset_request); ack(&f, true);
    CHECK(f.o.reset_result == SS_RESET_ACCEPTED && !f.o.permits);
    feed(&f, 10000); CHECK(f.o.blocks & SS_B_AGENT);
    f.i.agent_online = f.i.time_synced = true; feed(&f, 10000);
    CHECK(f.o.state == SS_READY);
    key(&f); CHECK(f.o.reset_result == SS_RESET_REJECTED);
}
static void reset_transaction(void)
{
    fixture_t f; ++cases; setup(&f, true);
    f.i.external_latches = 4; f.i.fault_generation = 7;
    key(&f); CHECK(f.o.reset_request && f.o.reset_fault_generation == 7);
    f.i.fault_generation = 8; ack(&f, true);
    CHECK(f.o.reset_result == SS_RESET_ABORTED && !f.o.permits);
    CHECK(f.o.reset_reject_blocks & SS_B_RESET_RACE);
    feed(&f, 10000); CHECK(!f.o.permits && !f.o.reset_request);
    key(&f); CHECK(f.o.reset_request); ack(&f, false);
    CHECK(f.o.reset_result == SS_RESET_ABORTED && !f.o.permits);
    key(&f); CHECK(f.o.reset_request);
    feed(&f, 1000000);
    CHECK(f.o.reset_result == SS_RESET_TIMED_OUT && !f.o.permits);
    /* Late acknowledgement cannot release the latch without a new key cycle. */
    ack(&f, true); CHECK(!f.o.permits);
    key(&f); CHECK(f.o.reset_request);
    f.i.reset_ack_token = f.o.reset_token;
    f.i.reset_ack_success = true; f.i.external_latches = 4;
    feed(&f, 10000);
    CHECK(f.o.reset_result == SS_RESET_ABORTED && (f.o.blocks & SS_B_LATCH));
}
static void reset_prerequisites(void)
{
    unsigned n; ++cases;
    for (n = 0; n < 10; ++n) {
        fixture_t f; setup(&f, true);
        switch(n) {
        case 0: f.i.config_valid = false; break;
        case 1: f.i.drives_healthy = false; break;
        case 2: f.i.system_healthy = false; break;
        case 3: f.i.charging = true; break;
        case 4: f.i.active_causes = 1; break;
        case 5: f.i.stationary = false; break;
        case 6: f.i.zero_targets = false; break;
        case 7: f.i.holding = false; break;
        case 8: f.i.hold_valid = false; break;
        default: f.i.running = true; break;
        }
        key(&f); CHECK(f.o.reset_result == SS_RESET_REJECTED);
        CHECK(f.o.reset_reject_blocks != 0 && !f.o.permits);
    }
}
static void held_boot_bounce_and_sample_loss(void)
{
    fixture_t f; ++cases;
    setup(&f, true);
    /* Reinitialize debounce to simulate button held at the first sample. */
    memset(&f.s.button, 0, sizeof(f.s.button));
    f.i.reset_pressed = true; feed(&f, 1000); feed(&f, 50000);
    feed(&f, 10000000); CHECK(!f.o.reset_request);
    f.i.reset_pressed = false; feed(&f, 1000); feed(&f, 50000);
    CHECK(!f.o.reset_request);
    f.i.reset_pressed = true; feed(&f, 1000); feed(&f, 20000);
    f.i.reset_pressed = false; feed(&f, 1000); feed(&f, 50000);
    CHECK(!f.o.reset_request); /* bounce does not become a press */
    f.i.reset_pressed = true; feed(&f, 1000); feed(&f, 50000);
    f.i.io_valid = false; feed(&f, 1000);
    f.i.reset_pressed = false; f.i.io_valid = true;
    feed(&f, 1000); feed(&f, 50000); CHECK(!f.o.reset_request);
    key(&f); CHECK(f.o.reset_request); ack(&f, true);
    feed(&f, 100000); CHECK(!f.o.reset_request);
}
static void loss_session_and_startup_stop_proof(void)
{
    fixture_t f; uint32_t epoch; ++cases; setup(&f, false);
    f.i.running = true; f.i.stationary = f.i.zero_targets = false;
    feed(&f, 10000); epoch = f.o.command_epoch;
    f.i.agent_online = false; feed(&f, 10000);
    CHECK(!f.o.permits && f.o.stop_request && f.o.invalidate_commands);
    CHECK(f.o.command_epoch != epoch);
    f.i.agent_online = true; ++f.i.session_id; feed(&f, 10000);
    CHECK(!f.o.permits && f.o.invalidate_commands);
    feed(&f, 10000); CHECK(f.o.blocks & SS_B_STOP_PROOF);
    f.i.running = false; f.i.stationary = f.i.zero_targets = true;
    feed(&f, 10000); CHECK(f.o.permits && !f.o.invalidate_commands);
    f.i.charging = true; feed(&f, 10000);
    CHECK(f.o.state == SS_CHARGING && f.o.permits == SS_P_CHASSIS && f.o.maintain_hold);
}
static void charging_chassis_permission(void)
{
    fixture_t f; ++cases; setup(&f,false);
    f.i.lift_homed=f.i.lift_position_valid=true;
    f.i.rotate_homed=f.i.rotate_position_valid=true;
    feed(&f,10000); CHECK(f.o.permits==31);
    f.i.running=true;f.i.stationary=f.i.zero_targets=false;
    f.i.charging=true;
    for(unsigned n=0;n<100;n++){
        feed(&f,10000);
        CHECK(f.o.permits==SS_P_CHASSIS && !f.o.stop_request);
        CHECK(f.o.state==SS_CHARGING && (f.o.blocks&SS_B_CHARGING));
    }
    f.i.agent_online=false;feed(&f,10000);CHECK(!f.o.permits);
    f.i.agent_online=true;feed(&f,10000);
    CHECK(!f.o.permits && (f.o.blocks&SS_B_STOP_PROOF));
    f.i.running=false;f.i.stationary=f.i.zero_targets=true;
    feed(&f,10000);CHECK(f.o.permits==SS_P_CHASSIS);
    f.i.drives_healthy=false;feed(&f,10000);CHECK(!f.o.permits);
    f.i.drives_healthy=true;feed(&f,10000);CHECK(f.o.permits==SS_P_CHASSIS);
    f.i.maintenance_active=true;feed(&f,10000);CHECK(!f.o.permits);
    setup(&f,true);f.i.charging=true;feed(&f,10000);
    CHECK(!f.o.permits && (f.o.blocks&SS_B_MANUAL));
    setup(&f,false);f.i.charging=true;f.i.external_latches=1;feed(&f,10000);
    CHECK(!f.o.permits && f.o.state==SS_FAULT);
}
static void freshness_boundaries(void)
{
    fixture_t f; unsigned n; ++cases;
    for (n = 0; n < 3; ++n) {
        uint32_t *stamp, ttl;
        setup(&f, false); feed(&f, 4000000);
        switch(n) {
        case 0: stamp = &f.i.io_stamp_us; ttl = cfg.io_ttl_us; break;
        case 1: stamp = &f.i.drive_stamp_us; ttl = cfg.drive_ttl_us; break;
        case 2: stamp = &f.i.hold_stamp_us; ttl = cfg.hold_ttl_us; break;
        default: stamp = &f.i.bms_stamp_us; ttl = cfg.bms_ttl_us; break;
        }
        if (n == 2) { f.s.admitted = false; } /* startup/recovery proof only */
        *stamp = f.i.now_us - ttl; step(&f); CHECK(f.o.permits);
        if (n == 2) f.s.admitted = false;
        --*stamp; step(&f); CHECK(!f.o.permits);
        *stamp = f.i.now_us + 1; step(&f); CHECK(!f.o.permits);
    }
}
static void wrap_and_long_run(void)
{
    fixture_t f; unsigned n; ++cases; setup(&f, true);
    feed(&f, UINT32_MAX - f.i.now_us - 25000);
    key(&f); CHECK(f.o.reset_request); ack(&f, true);
    feed(&f, 10000); CHECK(f.o.permits);
    /* 150 minutes: past signed-half-range and two 32-bit microsecond wraps. */
    for (n = 0; n < 9000; ++n) {
        feed(&f, 1000000);
        CHECK(f.o.permits && f.o.state == SS_READY && !f.o.reset_request);
    }
    setup(&f, true); feed(&f, UINT32_MAX - f.i.now_us - 150000);
    key(&f); CHECK(f.o.reset_request);
    feed(&f, 1000000); CHECK(f.o.reset_result == SS_RESET_TIMED_OUT);
}
static void fault_during_reset_and_held_key(void)
{
    fixture_t f; unsigned n; ++cases;
    for (n = 0; n < 3; ++n) {
        setup(&f, true); key(&f); CHECK(f.o.reset_request);
        switch(n) {
        case 0: f.i.active_causes = 1; break;
        case 1: f.i.charging = true; break;
        default: f.i.stationary = false; break;
        }
        ack(&f, true);
        CHECK(f.o.reset_result == SS_RESET_ABORTED && !f.o.permits);
        f.i.active_causes = 0; f.i.charging = false; f.i.soc_permille = 500; f.i.stationary = true;
        feed(&f, 10000); CHECK(!f.o.permits && !f.o.reset_request);
    }
    setup(&f, true);
    f.i.reset_pressed = true; feed(&f, 1000); feed(&f, 50000);
    for (n = 0; n < 10; ++n) { feed(&f, 1000000); CHECK(!f.o.reset_request); }
    f.i.reset_pressed = false; feed(&f, 1000); feed(&f, 50000);
    CHECK(f.o.reset_request); ack(&f, true);
    for (n = 0; n < 10; ++n) { feed(&f, 1000000); CHECK(!f.o.reset_request); }
}
static void local_home_before_agent(void)
{
    fixture_t f; ++cases; setup(&f,false);
    f.i.local_home_enabled=true;f.i.agent_online=false;f.i.time_synced=false;
    feed(&f,10000);
    const uint32_t home=SS_P_LIFT_HOME|SS_P_ROTATE_HOME;
    CHECK(f.o.permits==home && (f.o.blocks&SS_B_AGENT));
    f.i.running=true;f.i.stationary=f.i.zero_targets=false;
    feed(&f,10000);CHECK(f.o.permits==home);
    f.i.agent_online=f.i.time_synced=true;f.i.session_id++;
    feed(&f,10000);CHECK(f.o.permits==home);
    f.i.agent_online=false;feed(&f,10000);CHECK(f.o.permits==home);
    f.i.charging=true;feed(&f,10000);CHECK(f.o.permits==0);
    f.i.charging=false;feed(&f,10000);CHECK(f.o.permits==0);
    f.i.running=false;f.i.stationary=f.i.zero_targets=true;
    feed(&f,10000);CHECK(f.o.permits==home);
    f.i.external_latches=1;feed(&f,10000);CHECK(f.o.permits==0);
    f.i.external_latches=0;feed(&f,10000);CHECK(f.o.permits==0);
    key(&f);CHECK(f.o.reset_request);ack(&f,true);
    CHECK(f.o.permits==0);feed(&f,10000);CHECK(f.o.permits==home);
}
static void in03_reference_guard(void)
{
    fixture_t f; ++cases; setup(&f,true);
    f.i.remote_references_valid=false;
    f.i.active_causes=1;f.i.external_latches=1;
    key(&f);CHECK(f.o.reset_result==SS_RESET_REJECTED);
    f.i.active_causes=0;feed(&f,10000);
    key(&f);CHECK(f.o.reset_request);ack(&f,true);
    CHECK(f.o.reset_result==SS_RESET_ACCEPTED && f.i.external_latches==0);
    feed(&f,10000);CHECK(!f.o.permits && (f.o.blocks&SS_B_MANUAL));
    f.i.remote_reset=true;feed(&f,10000);
    CHECK(f.o.reset_result==SS_RESET_REJECTED && (f.o.reset_reject_blocks&SS_B_REFERENCE));

}
int main(void)
{
    {
        fixture_t f;setup(&f,true);f.i.walk_release_inhibited=true;
        key(&f);CHECK(f.o.reset_request);ack(&f,true);
        CHECK(f.o.reset_result==SS_RESET_ACCEPTED && !f.o.permits);
        feed(&f,10000);CHECK(!f.o.permits && (f.o.blocks&SS_B_DRIVES));
        f.i.walk_release_inhibited=false;f.i.drives_healthy=false;
        feed(&f,10000);CHECK(!f.o.permits);
        f.i.drives_healthy=true;feed(&f,10000);CHECK(f.o.permits);
    }
    charging_chassis_permission();in03_reference_guard();local_home_before_agent();
    startup_and_origins(); empty_and_invalid(); low_soc_is_report_only();
    bms_validity_still_required(); unknown_boot_and_offline_reset();
    reset_transaction(); reset_prerequisites(); held_boot_bounce_and_sample_loss();
    loss_session_and_startup_stop_proof(); freshness_boundaries(); wrap_and_long_run();
    fault_during_reset_and_held_key();
    printf("PASS: %u scenario groups, %u assertions\n", cases, checks);
    return 0;
}
