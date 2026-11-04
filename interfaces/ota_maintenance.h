#ifndef AMR_OTA_MAINTENANCE_H
#define AMR_OTA_MAINTENANCE_H
#include <stdbool.h>
#include <stdint.h>

/* OTA-IF17. Pure, single-owner state machine. No HAL, RTOS, Flash or ROS.
 * A session is a stale-request fence, NOT authentication. Nonzero owner survives
 * link loss. No state change here may directly enable an actuator. */
typedef enum { AMR_MAINT_NORMAL, AMR_MAINT_ACTIVE, AMR_MAINT_FAULT,
               AMR_MAINT_RECOVERY } amr_ota_maintenance_state_t;
enum {
    AMR_MAINT_B_STALE=1u, AMR_MAINT_B_ESTOP=2u, AMR_MAINT_B_STATIONARY=4u,
    AMR_MAINT_B_HOLD=8u, AMR_MAINT_B_CHARGING=16u, AMR_MAINT_B_ZERO=32u,
    AMR_MAINT_B_BOOT=64u, AMR_MAINT_B_STABLE=128u,
    AMR_MAINT_B_OWNER=256u, AMR_MAINT_B_BUSY=512u,
    AMR_MAINT_B_PERSISTENT=1024u, AMR_MAINT_B_LINK=2048u,
    AMR_MAINT_B_IO=4096u
};
typedef struct {
    uint32_t now_ms, local_recovery_epoch;
    bool fresh, physical_estop, stationary, holding, zero_targets;
    bool charging_known, charging, confirmed_application;
} amr_ota_maintenance_input_t;
/* RAM-only first transition evidence, retained across EXIT/ENTER until init.
 * IO/link evidence uses the last observed input, not a new physical sample. */
typedef enum { AMR_MAINT_FAULT_NONE, AMR_MAINT_FAULT_OBSERVE,
               AMR_MAINT_FAULT_IO, AMR_MAINT_FAULT_LINK } amr_ota_fault_source_t;
typedef struct {
    amr_ota_maintenance_input_t input;
    uint32_t reason, owner_session, epoch;
    amr_ota_fault_source_t source;
    bool valid;
} amr_ota_maintenance_fault_t;
typedef struct {
    amr_ota_maintenance_state_t state;
    uint32_t reason, epoch, owner_session, stamp_ms, stable_since_ms;
    uint32_t local_recovery_epoch, exit_recovery_epoch, accepted, rejected;
    bool observed, tracking, eligible, busy;
    amr_ota_maintenance_input_t last_input;
    amr_ota_maintenance_fault_t first_fault;
} amr_ota_maintenance_t;

void amr_ota_maintenance_init(amr_ota_maintenance_t *);
void amr_ota_maintenance_observe(amr_ota_maintenance_t *, const amr_ota_maintenance_input_t *);
/* Returns a reason bitmap, zero is success. ENTER is idempotent only for the
 * current owner in ACTIVE. One second continuously fresh admission is required.
 * EXIT requires verified CONFIRMED metadata, no IO, same owner and fresh gate;
 * never clears STAGED or uncertain metadata. It enters local recovery only. */
uint32_t amr_ota_maintenance_enter(amr_ota_maintenance_t *, uint32_t session, uint32_t now_ms);
uint32_t amr_ota_maintenance_exit(amr_ota_maintenance_t *, uint32_t session,
                                 uint32_t now_ms, bool persistent_confirmed);
bool amr_ota_maintenance_begin_io(amr_ota_maintenance_t *, uint32_t session, uint32_t now_ms);
void amr_ota_maintenance_end_io(amr_ota_maintenance_t *, bool success);
void amr_ota_maintenance_lost(amr_ota_maintenance_t *, uint32_t session);
bool amr_ota_maintenance_write_allowed(const amr_ota_maintenance_t *, uint32_t now_ms);
/* ACTIVE/FAULT block all recovery requests. RECOVERY requires hardware IN03;
 * board adapter must pass the IN03-only recovery epoch, not remote reset count. */
#endif
