#include "startup_gate_private.h"
#include "critical.h"

static amr_startup_status_t s_gate;
static amr_time_us_t s_admission_at;
static bool s_matured;

void amr_startup_gate_publish(const amr_startup_status_t *status,
    amr_time_us_t admitted_at, bool matured)
{
    amr_critical_enter();
    s_gate = *status; s_admission_at = admitted_at; s_matured = matured;
    amr_critical_exit();
}
void amr_startup_read(amr_startup_status_t *out)
{
    if (out == NULL) { return; }
    amr_critical_enter(); *out = s_gate; amr_critical_exit();
}
bool amr_startup_permitted(uint32_t permit, amr_time_us_t now)
{
    bool allowed;
    amr_critical_enter();
    allowed = !s_gate.enabled || (permit != 0u && s_gate.have_sample &&
        (uint32_t)(now - s_gate.stamp) < AMR_STARTUP_TTL_US &&
        (s_gate.decision.permits & permit) == permit);
    amr_critical_exit(); return allowed;
}
bool amr_startup_command_allowed(uint32_t permit, amr_time_us_t now,
                                 uint32_t source_age_us)
{
    bool allowed;
    amr_critical_enter();
    allowed = amr_startup_permitted(permit, now) && (!s_gate.enabled ||
        (source_age_us < 1000000u && (s_matured ||
         (uint32_t)(now - s_admission_at) >= source_age_us)));
    amr_critical_exit(); return allowed;
}
bool amr_startup_axis_allowed(mechanism_axis_t axis, mechanism_phase_t phase,
                              amr_time_us_t now)
{
    if (axis != MECHANISM_LIFT && axis != MECHANISM_ROTATE) { return false; }
    const uint32_t home = axis == MECHANISM_LIFT ? SS_P_LIFT_HOME : SS_P_ROTATE_HOME;
    const uint32_t position = axis == MECHANISM_LIFT ? SS_P_LIFT_POSITION : SS_P_ROTATE_POSITION;
    return amr_startup_permitted(phase == MECHANISM_MOVING ? position : home, now);
}
uint32_t amr_startup_action_epoch(void)
{
    uint32_t v; amr_critical_enter(); v=s_gate.action_epoch; amr_critical_exit(); return v;
}
bool amr_startup_link_pause_only(amr_time_us_t now)
{
    bool ok;amr_critical_enter();
    ok=!s_gate.enabled || (s_gate.have_sample && !s_gate.readonly &&
        (uint32_t)(now-s_gate.stamp)<AMR_STARTUP_TTL_US &&
        !(s_gate.decision.blocks & ~(uint32_t)(SS_B_AGENT|SS_B_STOP_PROOF)));
    amr_critical_exit();return ok;
}
bool amr_startup_charging_pause_only(amr_time_us_t now)
{
    bool ok;amr_critical_enter();
    ok=s_gate.enabled && s_gate.have_sample && !s_gate.readonly &&
        (uint32_t)(now-s_gate.stamp)<AMR_STARTUP_TTL_US &&
        (s_gate.decision.blocks & SS_B_CHARGING)!=0u &&
        !(s_gate.decision.blocks & ~(uint32_t)(SS_B_CHARGING|SS_B_AGENT|SS_B_STOP_PROOF));
    amr_critical_exit();return ok;
}
uint32_t amr_startup_recovery_epoch(void)
{
    uint32_t v; amr_critical_enter(); v=s_gate.recovery_epoch; amr_critical_exit(); return v;
}
uint32_t amr_startup_walk_recovery_epoch(void)
{
    uint32_t v;amr_critical_enter();v=s_gate.reset_accepted;amr_critical_exit();return v;
}
