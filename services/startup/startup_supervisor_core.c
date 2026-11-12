#include "startup_supervisor_core.h"
#include <string.h>
#include <limits.h>

static bool fresh(bool valid, uint32_t now, uint32_t stamp, uint32_t ttl)
{
    return valid && (uint32_t)(now - stamp) <= ttl;
}

static bool button_step(ss_button_t *b, bool valid, bool pressed,
                        uint32_t now, uint32_t debounce)
{
    bool changed;
    if (!valid) {
        memset(b, 0, sizeof(*b)); /* break sequence on sample loss */
        return false;
    }
    if (!b->tracking || pressed != b->candidate) {
        b->tracking = true;
        b->candidate = pressed;
        b->candidate_since_us = now;
        b->debounce_matured = false;
    }
    if (!b->debounce_matured &&
        (uint32_t)(now - b->candidate_since_us) >= debounce)
        b->debounce_matured = true;
    if (!b->debounce_matured) return false;
    changed = !b->stable_known || b->stable != pressed;
    b->stable_known = true;
    b->stable = pressed;
    if (!changed) return false;
    if (pressed) {
        b->pressed_cycle = b->armed;
        return false;
    }
    b->armed = true; /* held at boot must first be released */
    if (b->pressed_cycle) {
        b->pressed_cycle = false;
        return true;
    }
    return false;
}

amr_rc_t ss_init(ss_supervisor_t *s, const ss_config_t *cfg,
                 bool abnormal_or_unknown_boot)
{
    const uint32_t *v;
    size_t n;
    if (s == NULL || cfg == NULL) return AMR_ERR_PARAM;
    /* Explicit field array avoids assumptions about structure padding. */
    { const uint32_t values[] = {cfg->io_ttl_us, cfg->drive_ttl_us,
          cfg->hold_ttl_us, cfg->bms_ttl_us, cfg->debounce_us,
          cfg->reset_timeout_us};
      v = values;
      for (n = 0; n < sizeof(values) / sizeof(values[0]); ++n)
          if (v[n] == 0 || v[n] > INT32_MAX) return AMR_ERR_PARAM;
    }
    memset(s, 0, sizeof(*s));
    s->cfg = *cfg;
    s->manual_required = abnormal_or_unknown_boot;
    s->out.state = SS_INIT;
    s->epoch = 1;
    return AMR_OK;
}

amr_rc_t ss_step(ss_supervisor_t *s, const ss_input_t *in,
                 ss_output_t *out)
{
    ss_output_t o = {0};
    uint32_t common = 0, reset_blocks, remote;
    bool io_ok, stopped, event, session_changed = false;
    if (s == NULL || in == NULL || out == NULL || s->cfg.io_ttl_us == 0)
        return AMR_ERR_PARAM;
    io_ok = fresh(in->io_valid, in->now_us, in->io_stamp_us, s->cfg.io_ttl_us);
    stopped = fresh(in->hold_valid, in->now_us, in->hold_stamp_us,
                    s->cfg.hold_ttl_us) && in->stationary &&
                    in->zero_targets && in->holding && !in->running;
    /* SOC threshold/admission belongs to RK, including valid 0% samples.
     * Legacy low_soc output fields remain false for interface compatibility. */
    if (in->external_latches != 0) s->manual_required = true;
    if(in->maintenance_active || in->maintenance_recovery_required)s->manual_required=true;
    if(in->mechanism_recovery_required && (!s->previous_mechanism_recovery ||
       in->mechanism_recovery_generation!=s->previous_mechanism_recovery_generation)){s->manual_required=true;}
    s->previous_mechanism_recovery=in->mechanism_recovery_required;
    s->previous_mechanism_recovery_generation=in->mechanism_recovery_generation;
    if (!in->config_valid) common |= SS_B_CONFIG;
    if (!io_ok) common |= SS_B_IO;
    if (in->active_causes) common |= SS_B_ACTIVE_CAUSE;
    if (!in->drives_healthy || !fresh(in->drives_valid, in->now_us,
        in->drive_stamp_us, s->cfg.drive_ttl_us)) common |= SS_B_DRIVES;
    if (!in->system_healthy) common |= SS_B_SYSTEM;
    /* BMS communication/data validity is telemetry, never an admission gate. */
    if (in->charging) common |= SS_B_CHARGING;
    if(in->maintenance_active)common|=SS_B_MAINTENANCE;
    reset_blocks = common | (stopped ? 0u : SS_B_STOP_PROOF);
    if(in->remote_reset || (s->pending && s->pending_remote)){
        if(in->maintenance_recovery_required)reset_blocks|=SS_B_MAINTENANCE;
        if(!in->remote_references_valid){reset_blocks |= SS_B_REFERENCE;}
        if(!in->agent_online){reset_blocks |= SS_B_AGENT;}
    }
    remote = in->agent_online && in->time_synced ? 0u : SS_B_AGENT;
    if (s->have_session && s->previous_session != in->session_id)
        session_changed = true;
    s->have_session = true;
    s->previous_session = in->session_id;
    /* A button press begun inside maintenance is not a post-exit confirmation. */
    event = button_step(&s->button, io_ok && !in->maintenance_active, in->reset_pressed,
                         in->now_us, s->cfg.debounce_us);
    const bool remote_event=in->remote_reset && !event;
    event=event || in->remote_reset;

    if (s->pending) {
        o.reset_result = SS_RESET_PENDING;
        if (reset_blocks || in->fault_generation != s->pending_generation) {
            s->pending = false;
            o.reset_result = SS_RESET_ABORTED;
            o.reset_reject_blocks = reset_blocks |
                (in->fault_generation != s->pending_generation ?
                 (uint32_t)SS_B_RESET_RACE : 0u);
        } else if ((uint32_t)(in->now_us - s->pending_since_us) >=
                   s->cfg.reset_timeout_us) {
            s->pending = false;
            o.reset_result = SS_RESET_TIMED_OUT;
        } else if (in->reset_ack_token == s->token) {
            s->pending = false;
            if (in->reset_ack_success && in->external_latches == 0) {
                s->manual_required = !in->remote_references_valid;
                s->admitted = false;
                o.invalidate_commands = true;
                o.reset_result = SS_RESET_ACCEPTED;
            } else {
                o.reset_result = SS_RESET_ABORTED;
                o.reset_reject_blocks = SS_B_LATCH;
            }
        }
    } else if (event) {
        /* A normal running system cannot use IN03 as a reset/replay command. */
        if (reset_blocks || (!s->manual_required &&
                             in->external_latches == 0)) {
            o.reset_result = SS_RESET_REJECTED;
            o.reset_reject_blocks = reset_blocks ? reset_blocks : SS_B_RESET_NOT_NEEDED;
        } else {
            s->pending = true;
            s->pending_remote = remote_event;
            s->pending_since_us = in->now_us;
            s->pending_generation = in->fault_generation;
            if (++s->token == 0) ++s->token;
            o.reset_request = true;
            o.reset_result = SS_RESET_PENDING;
        }
    }
    o.reset_token = s->token;
    o.reset_fault_generation = s->pending_generation;
    o.blocks = common | remote;
    if(in->walk_release_inhibited) o.blocks |= SS_B_DRIVES;
    if (s->manual_required) o.blocks |= SS_B_MANUAL;
    if (in->external_latches) o.blocks |= SS_B_LATCH;
    /* Charging blocks mechanisms, not an already admitted chassis. */
    if ((o.blocks & ~(uint32_t)SS_B_CHARGING) || session_changed || s->pending)
        s->admitted = false;

    if (!s->initialized) {
        s->initialized = true;
        o.state = SS_SELFTEST;
    } else if (in->external_latches) {
        o.state = SS_FAULT;
    } else if (common & ~(uint32_t)SS_B_CHARGING) {
        o.state = SS_SAFE_STOP;
    } else if (s->manual_required || s->pending) {
        o.state = SS_IDLE;
    } else if (remote || in->walk_release_inhibited || session_changed || o.reset_result == SS_RESET_ACCEPTED) {
        o.state = SS_SELFTEST;
    } else if (!s->admitted && !stopped) {
        o.blocks |= SS_B_STOP_PROOF;
        o.state = SS_SELFTEST;
    } else {
        s->admitted = true;
        o.state = in->charging ? SS_CHARGING : (in->running ? SS_RUNNING : SS_READY);
        o.permits = SS_P_CHASSIS;
        if (!in->charging) o.permits |= SS_P_LIFT_HOME | SS_P_ROTATE_HOME;
        if (!in->charging && in->lift_homed && in->lift_position_valid)
            o.permits |= SS_P_LIFT_POSITION;
        if (!in->charging && in->rotate_homed && in->rotate_position_valid)
            o.permits |= SS_P_ROTATE_POSITION;
    }
    /* Independent local admission survives ROS session changes, but never
     * safety/manual/charging blocks. Initial grant still requires stop proof. */
    if (!in->local_home_enabled || common || s->manual_required || s->pending ||
        in->external_latches || in->walk_release_inhibited ||
        o.reset_result == SS_RESET_ACCEPTED) s->local_admitted = false;
    else if (stopped) s->local_admitted = true;
    if (s->local_admitted) o.permits |= SS_P_LIFT_HOME | SS_P_ROTATE_HOME;
    if ((s->previous_permits & ~o.permits) || session_changed)
        o.invalidate_commands = true;
    if (o.invalidate_commands && ++s->epoch == 0) ++s->epoch;
    o.command_epoch = s->epoch;
    o.stop_request = o.permits == 0;
    o.maintain_hold = true; /* never cut holding power as a low-SOC response */
    s->previous_permits = o.permits;
    s->out = o;
    *out = o;
    return AMR_OK;
}
