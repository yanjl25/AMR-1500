#ifndef AMR_STARTUP_SUPERVISOR_H
#define AMR_STARTUP_SUPERVISOR_H
#include "startup_supervisor_core.h"
#include "mechanism_action.h"

#define AMR_STARTUP_TTL_US 30000u
#define SS_B_READONLY (1u << 14)

typedef struct {
    bool readonly, in03_enabled, require_manual_boot;
    ss_config_t timing;
} amr_startup_config_t;

typedef struct {
    ss_output_t decision;
    bool enabled, readonly, in03_enabled, have_sample;
    amr_time_us_t stamp;
    uint32_t action_epoch, recovery_epoch, reset_accepted, reset_rejected;
    ss_reset_result_t last_reset_result;
    uint32_t remote_reset_accepted, remote_reset_blocks;
    ss_reset_result_t remote_reset_result;
    uint32_t last_reset_blocks;
} amr_startup_status_t;

/** Boot-only after safety init. Never grants a permission at initialization. */
amr_rc_t amr_startup_init(const amr_startup_config_t *config);
/** SupervisorTask-only. Input is collected from actual fresh source evidence.
 * Revalidates safety owner generation and performs guarded local reset only.
 * No CAN, reset/NRST, output power control, allocations or networking. */
amr_rc_t amr_startup_update(const ss_input_t *input);
/* Task-context queue, same guarded transaction as IN03; never homes or resets MCU. */
amr_rc_t amr_startup_request_remote_reset(amr_time_us_t now);
void amr_startup_cancel_remote_reset(void);
void amr_startup_read(amr_startup_status_t *out);
/** Defaults to legacy behavior only when never enabled in this build/runtime.
 * Enabled supervision fails closed when its own heartbeat is stale. */
bool amr_startup_permitted(uint32_t permit, amr_time_us_t now);
bool amr_startup_command_allowed(uint32_t permit, amr_time_us_t now,
                                 uint32_t source_age_us);
bool amr_startup_axis_allowed(mechanism_axis_t axis, mechanism_phase_t phase,
                              amr_time_us_t now);
/** True only when no real safety/manual/driver/charging block is present.
 * Used for a zero-only communication pause; never grants actuator permission. */
bool amr_startup_link_pause_only(amr_time_us_t now);
/** Fresh charging-only inhibition (optionally link loss/stop proof).
 * A normal zero-only pause, never permission to drive or bypass a real fault. */
bool amr_startup_charging_pause_only(amr_time_us_t now);
uint32_t amr_startup_action_epoch(void);
uint32_t amr_startup_recovery_epoch(void);
/* Every successful recovery (IN03 or remote), for released walk drives only.
 * Fault recovery never advances the mechanism reinitialization epoch. */
uint32_t amr_startup_walk_recovery_epoch(void);
#endif
