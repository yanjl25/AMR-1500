#ifndef AMR_STARTUP_SUPERVISOR_CORE_H
#define AMR_STARTUP_SUPERVISOR_CORE_H

/* Startup decision core: no HAL, RTOS, ROS, GPIO or global fault writes. */
#include "amr_types.h"

typedef enum {
    SS_INIT, SS_SELFTEST, SS_IDLE, SS_READY, SS_RUNNING,
    SS_CHARGING, SS_SAFE_STOP, SS_FAULT
} ss_state_t;

enum {
    SS_B_CONFIG = 1u << 0, SS_B_IO = 1u << 1,
    SS_B_ACTIVE_CAUSE = 1u << 2, SS_B_DRIVES = 1u << 3,
    SS_B_SYSTEM = 1u << 4, SS_B_BMS = 1u << 5, /* BMS reserved; telemetry no longer blocks */
    SS_B_CHARGING = 1u << 6, /* mechanism/reset inhibition; chassis may be permitted */
    SS_B_LOW_SOC = 1u << 7, /* LOW_SOC reserved, never raised */
    SS_B_MANUAL = 1u << 8, SS_B_LATCH = 1u << 9,
    SS_B_AGENT = 1u << 10, SS_B_STOP_PROOF = 1u << 11,
    SS_B_RESET_RACE = 1u << 12, SS_B_RESET_NOT_NEEDED = 1u << 13,
    SS_B_MAINTENANCE = 1u << 14, SS_B_REFERENCE = 1u << 15
};
enum {
    SS_P_CHASSIS = 1u << 0, SS_P_LIFT_HOME = 1u << 1,
    SS_P_LIFT_POSITION = 1u << 2, SS_P_ROTATE_HOME = 1u << 3,
    SS_P_ROTATE_POSITION = 1u << 4
};
typedef enum {
    SS_RESET_NONE, SS_RESET_REJECTED, SS_RESET_PENDING,
    SS_RESET_ACCEPTED, SS_RESET_ABORTED, SS_RESET_TIMED_OUT
} ss_reset_result_t;

typedef struct {
    uint32_t io_ttl_us, drive_ttl_us, hold_ttl_us, bms_ttl_us;
    uint32_t debounce_us, reset_timeout_us;
} ss_config_t;

typedef struct {
    uint32_t now_us;
    bool config_valid, system_healthy;
    bool io_valid; uint32_t io_stamp_us;
    bool reset_pressed; /* normalized after confirmed IN03 electrical mapping */
    bool remote_reset, remote_references_valid;
    /* Trusted references gate ROS reset and post-ack motion admission.
     * IN03 may acknowledge without them, but manual inhibition remains. */
    bool maintenance_active, maintenance_recovery_required;
    uint32_t active_causes, external_latches, fault_generation;
    bool drives_valid, drives_healthy; uint32_t drive_stamp_us;
    bool walk_release_inhibited; /* reset may acknowledge healthy released wheels;
                                  * motion remains blocked until re-enabled */
    bool hold_valid, stationary, zero_targets, holding;
    uint32_t hold_stamp_us;
    bool bms_valid, bms_online, charging; uint32_t bms_stamp_us;
    uint16_t soc_permille;
    bool agent_online, time_synced; uint32_t session_id;
    bool local_home_enabled; /* Local HOME only; remote motion still needs Agent. */
    bool lift_homed, lift_position_valid;
    bool rotate_homed, rotate_position_valid;
    bool running;
    bool mechanism_recovery_required; /* HOME/velocity fault; IN03 can rearm without a global latch */
    uint32_t mechanism_recovery_generation;
    /* Adapter must atomically revalidate token/generation/causes before clearing.
     * Clearing failure must retain source latches; no partial grant is allowed. */
    uint32_t reset_ack_token;
    bool reset_ack_success;
} ss_input_t;

typedef struct {
    bool candidate, stable, stable_known, armed, pressed_cycle;
    bool tracking, debounce_matured;
    uint32_t candidate_since_us;
} ss_button_t;

typedef struct {
    ss_state_t state;
    uint32_t blocks, permits;
    bool low_soc_active, low_soc_latched, low_battery_report; /* retired: always false */
    bool stop_request, maintain_hold, invalidate_commands;
    uint32_t command_epoch;
    ss_reset_result_t reset_result;
    uint32_t reset_reject_blocks, reset_token, reset_fault_generation;
    bool reset_request;
} ss_output_t;

typedef struct {
    ss_config_t cfg;
    ss_button_t button;
    bool initialized, manual_required, admitted;
    bool local_admitted;
    bool pending, pending_remote; uint32_t pending_since_us, pending_generation, token;
    uint32_t epoch, previous_permits, previous_session;
    bool have_session;
    bool previous_mechanism_recovery;
    uint32_t previous_mechanism_recovery_generation;
    ss_output_t out;
} ss_supervisor_t;

amr_rc_t ss_init(ss_supervisor_t *s, const ss_config_t *cfg,
                 bool abnormal_or_unknown_boot);
amr_rc_t ss_step(ss_supervisor_t *s, const ss_input_t *in,
                 ss_output_t *out);
#endif
