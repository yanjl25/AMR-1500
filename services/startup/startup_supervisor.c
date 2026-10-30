#include "startup_supervisor.h"
#include "critical.h"
#include "safety_supervisor.h"
#include "cmd_snapshot.h"
#include "state_snapshot.h"
#include "startup_gate_private.h"
#include <string.h>

static ss_supervisor_t s_core;
static amr_startup_config_t s_config;
static amr_startup_status_t s_status;
static uint32_t s_reset_token;
static uint32_t s_previous_permits;
static amr_time_us_t s_admission_at;
static bool s_admission_matured;

_Static_assert((int)SS_INIT == (int)FSM_INIT && (int)SS_FAULT == (int)FSM_FAULT &&
    (int)SS_SELFTEST == (int)FSM_SELFTEST && (int)SS_READY == (int)FSM_READY &&
    (int)SS_RUNNING == (int)FSM_RUNNING && (int)SS_IDLE == (int)FSM_IDLE &&
    (int)SS_CHARGING == (int)FSM_CHARGING && (int)SS_SAFE_STOP == (int)FSM_SAFE_STOP,
    "Startup decision state must match published FSM");

static void advance(uint32_t *v) { if (++*v == 0u) { ++*v; } }

amr_rc_t amr_startup_init(const amr_startup_config_t *config)
{
    if (config == NULL) { return AMR_ERR_PARAM; }
    const amr_rc_t rc = ss_init(&s_core, &config->timing, config->require_manual_boot);
    if (rc != AMR_OK) { return rc; }
    amr_critical_enter();
    s_config = *config;
    memset(&s_status, 0, sizeof(s_status));
    s_status.enabled = true;
    s_status.readonly = config->readonly;
    s_status.in03_enabled = config->in03_enabled;
    s_status.action_epoch = s_status.recovery_epoch = 1u;
    s_reset_token = s_previous_permits = 0u;
    s_admission_at = 0u; s_admission_matured = false;
    /* SOC policy is owned by RK; STM32 retains BMS freshness/charging gates. */
    amr_startup_gate_publish(&s_status,s_admission_at,s_admission_matured);
    amr_critical_exit();
    return AMR_OK;
}

amr_rc_t amr_startup_update(const ss_input_t *input)
{
    if (input == NULL || !s_status.enabled) { return AMR_ERR_PARAM; }
    ss_input_t in = *input;
    ss_output_t out;
    /* Only this owner may supply acknowledgements; external input cannot forge one. */
    in.reset_ack_token = 0u; in.reset_ack_success = false;
    if (!s_config.in03_enabled) { in.reset_pressed = false; }
    amr_critical_enter();
    if (s_status.have_sample && (uint32_t)(in.now_us - s_status.stamp) >= AMR_STARTUP_TTL_US) {
        /* Consumers have already revoked this stale gate. A resumed owner must
         * require real stop proof and discard old commands before readmission. */
        s_core.admitted = false;
        s_core.local_admitted = false;
        s_previous_permits = 0u;
        advance(&s_status.action_epoch);
        cmd_snapshot_invalidate();
    }
    in.external_latches = amr_safety_faults();
    in.fault_generation = amr_safety_fault_generation();
    /* Recheck the direct safety inputs as well as the caller's source snapshot. */
    if (amr_safety_src_active(AMR_SSRC_ESTOP) ||
        amr_safety_src_active(AMR_SSRC_BUMPER_FRONT) ||
        amr_safety_src_active(AMR_SSRC_BUMPER_REAR)) {
        in.active_causes |= FAULT_BIT_ESTOP;
    }
    amr_rc_t rc = ss_step(&s_core, &in, &out);
    if (rc != AMR_OK) { amr_critical_exit(); return rc; }
    if (s_reset_token != 0u && s_core.pending &&
        out.reset_result == SS_RESET_PENDING && s_reset_token == out.reset_token) {
        const fault_bitmap_t faults = amr_safety_faults();
        rc = (faults & ~amr_safety_owned_mask()) ? AMR_ERR_STATE : AMR_OK;
        if (rc == AMR_OK && faults != 0u) { rc = amr_safety_clear(faults); }
        in.external_latches = amr_safety_faults();
        in.reset_ack_token = s_reset_token;
        in.reset_ack_success = rc == AMR_OK && in.external_latches == 0u;
        rc = ss_step(&s_core, &in, &out);
    }
    s_reset_token = out.reset_request ? out.reset_token : 0u;
    if (out.reset_result == SS_RESET_ACCEPTED) {
        ++s_status.reset_accepted;
        advance(&s_status.recovery_epoch);
        cmd_snapshot_confirm_local_reset();
    }
    if (out.reset_result == SS_RESET_REJECTED || out.reset_result == SS_RESET_ABORTED ||
        out.reset_result == SS_RESET_TIMED_OUT) { ++s_status.reset_rejected; }
    if (out.reset_result != SS_RESET_NONE && out.reset_result != SS_RESET_PENDING) {
        s_status.last_reset_result = out.reset_result;
        s_status.last_reset_blocks = out.reset_reject_blocks;
    }
    if (s_config.readonly) {
        out.permits = 0u; out.stop_request = true; out.blocks |= SS_B_READONLY;
        if (out.state == SS_READY || out.state == SS_RUNNING) { out.state = SS_IDLE; }
    }
    /* Only a global stop/session boundary invalidates all actions. Losing a
     * POSITION bit during an intentional HOME must not cancel that HOME. */
    if ((s_previous_permits != 0u && out.permits == 0u) ||
        (out.invalidate_commands && out.permits == 0u) ||
        out.reset_result == SS_RESET_ACCEPTED) {
        advance(&s_status.action_epoch);
        cmd_snapshot_invalidate();
    }
    if (out.permits == 0u) {
        cmd_snapshot_t cmd;
        cmd_snapshot_read(&cmd);
        if (cmd.validity.seq != 0u) { cmd_snapshot_invalidate(); }
    }
    if (s_previous_permits == 0u && out.permits != 0u) {
        s_admission_at = in.now_us; s_admission_matured = false;
        /* Drop every pre-admission local snapshot, even if its TTL survives. */
        cmd_snapshot_invalidate();
    }
    if (!s_admission_matured && out.permits != 0u &&
        (uint32_t)(in.now_us - s_admission_at) >= 1000000u) {
        s_admission_matured = true;
    }
    s_previous_permits = out.permits;
    s_status.decision = out; s_status.have_sample = true; s_status.stamp = in.now_us;
    amr_startup_gate_publish(&s_status,s_admission_at,s_admission_matured);
    state_snapshot_set_fsm((fsm_state_t)out.state);
    amr_critical_exit();
    return rc;
}
