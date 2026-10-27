#ifndef AMR_OTA_UPDATE_H
#define AMR_OTA_UPDATE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define AMR_OTA_APP_BASE UINT32_C(0x08010000)
#define AMR_OTA_APP_SIZE UINT32_C(0x70000)
#define AMR_OTA_META_A UINT32_C(0x700000)
#define AMR_OTA_META_B UINT32_C(0x701000)
#define AMR_OTA_CANDIDATE UINT32_C(0x702000)
#define AMR_OTA_ROLLBACK UINT32_C(0x800000)
#define AMR_OTA_END UINT32_C(0x900000)
#define AMR_OTA_SECTOR_SIZE 4096u
#define AMR_OTA_HEADER_SIZE 64u
#define AMR_OTA_RECORD_SIZE 128u
#define AMR_OTA_INTERFACE 401u
#define AMR_OTA_BOARD_CLASS UINT32_C(0xF4070001)
#define AMR_OTA_BOOT_ABI 2u
#define AMR_OTA_HANDOFF_BASE UINT32_C(0x2001FF80)

typedef enum {
    AMR_OTA_OK = 0, AMR_OTA_INVALID, AMR_OTA_IO_ERROR,
    AMR_OTA_EMPTY, AMR_OTA_CORRUPT, AMR_OTA_CONFLICT, AMR_OTA_AUTH_REQUIRED
} amr_ota_rc_t;

typedef struct {
    uint32_t size, crc32, version, interface_version, load_address;
} amr_ota_image_t;

typedef enum {
    AMR_OTA_CONFIRMED = 1, AMR_OTA_STAGED, AMR_OTA_BACKUP_READY,
    AMR_OTA_INSTALLING, AMR_OTA_TRIAL, AMR_OTA_RESTORING
} amr_ota_state_t;

typedef struct {
    uint32_t generation;
    amr_ota_state_t state;
    uint32_t trial_attempts;
    amr_ota_image_t active, candidate, rollback;
} amr_ota_metadata_t;

/* Synchronous, single owner, no ISR. true means the entire operation completed.
 * Callbacks must have platform timeouts and implement NOR erase/program rules.
 * Buffers are borrowed only for the duration of each call. No hidden retries.
 * This module only accesses the two fixed metadata sectors, never arbitrary IO.
 */
typedef struct {
    void *context;
    bool (*read)(void *, uint32_t, uint8_t *, size_t);
    bool (*erase_sector)(void *, uint32_t);
    bool (*program)(void *, uint32_t, const uint8_t *, size_t);
} amr_ota_io_t;

typedef enum {
    AMR_OTA_BACKUP_VERIFIED, AMR_OTA_BEGIN_INSTALL,
    AMR_OTA_INSTALL_VERIFIED, AMR_OTA_TRY_ONCE,
    AMR_OTA_CONFIRM, AMR_OTA_REQUEST_RESTORE, AMR_OTA_RESTORE_VERIFIED
} amr_ota_event_t;

typedef enum {
    AMR_OTA_MAINTENANCE, AMR_OTA_BOOT_ACTIVE, AMR_OTA_MAKE_BACKUP,
    AMR_OTA_INSTALL, AMR_OTA_BOOT_TRIAL, AMR_OTA_RESTORE
} amr_ota_plan_t;

bool amr_ota_range_contains(uint32_t base, uint32_t capacity,
                            uint32_t address, uint32_t length);
uint32_t amr_ota_crc32(const uint8_t *data, size_t length);
/* Streaming CRC: start UINT32_MAX, update, then xor UINT32_MAX. */
uint32_t amr_ota_crc32_update(uint32_t crc, const uint8_t *data, size_t length);
bool amr_ota_vectors_valid(const amr_ota_image_t *image, const uint8_t vectors[8]);
bool amr_ota_image_valid(const amr_ota_image_t *image);
/* CRC and vectors, not authentication. length must exactly match image->size. */
bool amr_ota_image_check(const amr_ota_image_t *image,
                          const uint8_t *bytes, size_t length);
/* Development format only. false rejects unsigned packages. Output unchanged
 * on any error. A decoded header alone never authorizes installation. */
amr_ota_rc_t amr_ota_header_decode(const uint8_t header[AMR_OTA_HEADER_SIZE],
                                  bool allow_unsigned_lab, amr_ota_image_t *out);
amr_ota_rc_t amr_ota_metadata_encode(const amr_ota_metadata_t *metadata,
                                    uint8_t out[AMR_OTA_RECORD_SIZE]);
amr_ota_rc_t amr_ota_metadata_decode(const uint8_t bytes[AMR_OTA_RECORD_SIZE],
                                    amr_ota_metadata_t *out);
/* Both blank -> EMPTY; invalid records -> CORRUPT; any read failure -> IO_ERROR.
 * store assigns generation and alternates slots; never erases latest valid copy.
 * Failure may still leave a fully committed new record: reload before retrying.
 */
amr_ota_rc_t amr_ota_metadata_load(const amr_ota_io_t *io,
                                 amr_ota_metadata_t *out, unsigned *slot);
amr_ota_rc_t amr_ota_metadata_store(const amr_ota_io_t *io,
                                  const amr_ota_metadata_t *metadata);
/* Pure transitions only. Caller must verify IO result and persist the returned
 * metadata BEFORE erase/boot. Verified events require whole-image verification.
 * No mutation on rejected event. in/out may alias. No allocation or device IO.
 */
amr_ota_rc_t amr_ota_stage(const amr_ota_metadata_t *in,
                          const amr_ota_image_t *candidate, amr_ota_metadata_t *out);
amr_ota_rc_t amr_ota_transition(const amr_ota_metadata_t *in,
                               amr_ota_event_t event, amr_ota_metadata_t *out);
/* internal_matches means active for CONFIRMED/STAGED, candidate for TRIAL.
 * candidate_ok and rollback_ok mean bytes checked against their descriptors.
 * BOOT_TRIAL requires TRY_ONCE + successful store before actually branching.
 */
amr_ota_plan_t amr_ota_plan(const amr_ota_metadata_t *metadata,
                           bool internal_matches, bool candidate_ok, bool rollback_ok);

#endif
