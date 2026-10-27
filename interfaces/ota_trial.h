#ifndef AMR_OTA_TRIAL_H
#define AMR_OTA_TRIAL_H
#include "ota_update.h"

#define AMR_OTA_HANDOFF_SIZE 64u
#define AMR_OTA_REQUEST_SIZE 32u
#define AMR_OTA_CONFIRM_MS 60000u
#define AMR_OTA_HEALTHY_MS 1000u
#define AMR_OTA_SAMPLE_GAP_MS 50u

typedef enum {
    AMR_OTA_HANDOFF_CONFIRMED, AMR_OTA_HANDOFF_TRIAL,
    AMR_OTA_HANDOFF_JUST_CONFIRMED, AMR_OTA_HANDOFF_RECOVERED
} amr_ota_handoff_kind_t;
typedef struct {
    amr_ota_handoff_kind_t kind;
    uint32_t epoch, generation;
    amr_ota_image_t image;
    uint32_t boot_build_id;
    bool application_entered; /* App claims once; stale direct entry is blocked. */
} amr_ota_handoff_t;
typedef struct {
    uint32_t epoch, generation, image_crc, version, healthy_ms, elapsed_ms;
} amr_ota_confirm_request_t;

bool amr_ota_handoff_encode(const amr_ota_handoff_t *in, uint8_t out[64]);
bool amr_ota_handoff_decode(const uint8_t in[64], amr_ota_handoff_t *out);
bool amr_ota_request_encode(const amr_ota_confirm_request_t *in, uint8_t out[32]);
bool amr_ota_request_decode(const uint8_t in[32], amr_ota_confirm_request_t *out);
/* software_reset_only is a platform-validated reset cause, not merely any reset.
 * Caller must consume/clear the request BEFORE attempting persistent confirm. */
bool amr_ota_request_matches(const amr_ota_handoff_t *handoff,
    const amr_ota_confirm_request_t *request, const amr_ota_metadata_t *metadata,
    bool software_reset_only);

typedef enum { AMR_TRIAL_BLOCKED, AMR_TRIAL_CONFIRMED, AMR_TRIAL_OBSERVING,
               AMR_TRIAL_REQUESTED, AMR_TRIAL_EXPIRED } amr_ota_trial_phase_t;
typedef enum { AMR_TRIAL_WAIT, AMR_TRIAL_CONFIRM_RESET, AMR_TRIAL_TIMEOUT_RESET } amr_ota_trial_event_t;
typedef struct { bool tasks_ok, config_ok, io_ok, drives_ok; } amr_ota_trial_health_t;
typedef struct {
    amr_ota_handoff_t handoff;
    amr_ota_trial_phase_t phase;
    uint32_t started_ms, healthy_since_ms, previous_ms;
    bool tracking, have_sample, manual_required;
    amr_ota_confirm_request_t request;
} amr_ota_trial_t;
/* Inputs are borrowed, output state owned by caller, single task/no ISR.
 * Invalid handoff stays blocked and expires; never infer confirmed from zero.
 * A later healthy sample cannot revive REQUESTED/EXPIRED states. */
void amr_ota_trial_begin(amr_ota_trial_t *state,
    const amr_ota_handoff_t *handoff, uint32_t now_ms);
amr_ota_trial_event_t amr_ota_trial_step(amr_ota_trial_t *state,
    uint32_t now_ms, const amr_ota_trial_health_t *health);
bool amr_ota_trial_readonly(const amr_ota_trial_t *state);
#endif
