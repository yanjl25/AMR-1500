#ifndef AMR_OTA_BOOT_H
#define AMR_OTA_BOOT_H
#include "ota_update.h"
#include "ota_trial.h"

/* Single synchronous maintenance owner. Callbacks own their timeouts; no ISR.
 * Internal callbacks may access ONLY the fixed application area. Erase clears
 * the entire application; program buffers reside in SRAM. No heap allocation.
 */
typedef struct {
    amr_ota_io_t nor;
    void *context;
    bool (*app_read)(void *, uint32_t, uint8_t *, size_t);
    bool (*app_erase)(void *);
    bool (*app_program)(void *, uint32_t, const uint8_t *, size_t);
    void (*feed)(void *);
} amr_ota_boot_io_t;

typedef struct {
    amr_ota_plan_t action;
    amr_ota_rc_t error;
    amr_ota_state_t state;
} amr_ota_boot_result_t;

/* Does IO and commits transitions. Only BOOT_ACTIVE/BOOT_TRIAL results authorize
 * a branch to APP_BASE. All other results mean maintenance. It never branches.
 */
amr_ota_boot_result_t amr_ota_boot_run(const amr_ota_boot_io_t *io, bool unsigned_lab);
/* Explicit maintenance only. initialize requires two blank metadata records;
 * stage requires confirmed metadata and checks header + full external image.
 * confirm requires business self-tests completed by CALLER; this function checks
 * actual candidate bytes and trial state but cannot certify vehicle health.
 */
amr_ota_rc_t amr_ota_boot_initialize(const amr_ota_boot_io_t *io, const amr_ota_image_t *baseline);
amr_ota_rc_t amr_ota_boot_stage(const amr_ota_boot_io_t *io, bool unsigned_lab);
amr_ota_rc_t amr_ota_boot_confirm(const amr_ota_boot_io_t *io);
amr_ota_rc_t amr_ota_boot_accept_request(const amr_ota_boot_io_t *io,
    const amr_ota_handoff_t *handoff,const amr_ota_confirm_request_t *request,
    bool software_reset_only,bool unsigned_lab);
#endif
