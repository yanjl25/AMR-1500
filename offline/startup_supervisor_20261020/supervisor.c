#include "supervisor.h"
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
    bool io_ok, bms_ok, stopped, event, session_changed = false;
    if (s == NULL || in == NULL || out == NULL || s->cfg.io_ttl_us == 0)
        return AMR_ERR_PARAM;
    io_ok = fresh(in->io_valid, in->now_us, in->io_stamp_us, s->cfg.io_ttl_us);
    bms_ok = in->bms_online && in->soc_permille <= 1000 &&
        fresh(in->bms_valid, in->now_us, in->bms_stamp_us, s->cfg.bms_ttl_us);
    stopped = fresh(in->hold_valid, in->now_us, in->hold_stamp_us,
                    s->cfg.hold_ttl_us) && in->stationary &&
                    in->zero_targets && in->holding && !in->running;
    o.low_soc_active = bms_ok && in->soc_permille <= 50;
    if (o.low_soc_active) s->low_latched = true;
    if (in->external_latches != 0 || s->low_latched) s->manual_required = true;
    if (!in->config_valid) common |= SS_B_CONFIG;
    if (!io_ok) common |= SS_B_IO;
    if (in->active_causes) common |= SS_B_ACTIVE_CAUSE;
    if (!in->drives_healthy || !fresh(in->drives_valid, in->now_us,
        in->drive_stamp_us, s->cfg.drive_ttl_us)) common |= SS_B_DRIVES;
    if (!in->system_healthy) common |= SS_B_SYSTEM;
    if (!bms_ok) common |= SS_B_BMS;
    if (in->charging) common |= SS_B_CHARGING;
    if (o.low_soc_active) common |= SS_B_LOW_SOC;
    reset_blocks = common | (stopped ? 0u : SS_B_STOP_PROOF);
    remote = in->agent_online && in->time_synced ? 0u : SS_B_AGENT;
    if (s->have_session && s->previous_session != in->session_id)
        session_changed = true;
    s->have_session = true;
    s->previous_session = in->session_id;
    event = button_step(&s->button, io_ok, in->reset_pressed,
                         in->now_us, s->cfg.debounce_us);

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
                s->low_latched = false;
                s->manual_required = false;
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
        if (reset_blocks || (!s->manual_required && !s->low_latched &&
                             in->external_latches == 0)) {
            o.reset_result = SS_RESET_REJECTED;
            o.reset_reject_blocks = reset_blocks ? reset_blocks : SS_B_RESET_NOT_NEEDED;
        } else {
            s->pending = true;
            s->pending_since_us = in->now_us;
            s->pending_generation = in->fault_generation;
            if (++s->token == 0) ++s->token;
            o.reset_request = true;
            o.reset_result = SS_RESET_PENDING;
        }
    }
    o.reset_token = s->token;
    o.reset_fault_generation = s->pending_generation;
    o.low_soc_latched = s->low_latched;
    o.low_battery_report = s->low_latched;
    o.blocks = common | remote;
    if (s->low_latched) o.blocks |= SS_B_LOW_SOC;
    if (s->manual_required) o.blocks |= SS_B_MANUAL;
    if (in->external_latches) o.blocks |= SS_B_LATCH;
    if (o.blocks || session_changed || s->pending) s->admitted = false;

    if (!s->initialized) {
        s->initialized = true;
        o.state = SS_SELFTEST;
    } else if (s->low_latched || in->external_latches) {
        o.state = SS_FAULT;
    } else if (common & ~(uint32_t)SS_B_CHARGING) {
        o.state = SS_SAFE_STOP;
    } else if (in->charging) {
        o.state = SS_CHARGING;
    } else if (s->manual_required || s->pending) {
        o.state = SS_IDLE;
    } else if (remote || session_changed || o.reset_result == SS_RESET_ACCEPTED) {
        o.state = SS_SELFTEST;
    } else if (!s->admitted && !stopped) {
        o.blocks |= SS_B_STOP_PROOF;
        o.state = SS_SELFTEST;
    } else {
        s->admitted = true;
        o.state = in->running ? SS_RUNNING : SS_READY;
        o.permits = SS_P_CHASSIS | SS_P_LIFT_HOME | SS_P_ROTATE_HOME;
        if (in->lift_homed && in->lift_position_valid)
            o.permits |= SS_P_LIFT_POSITION;
        if (in->rotate_homed && in->rotate_position_valid)
            o.permits |= SS_P_ROTATE_POSITION;
    }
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
