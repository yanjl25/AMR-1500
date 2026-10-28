#ifndef AMR_FIRMWARE_DIAGNOSTICS_H
#define AMR_FIRMWARE_DIAGNOSTICS_H
#include "motor_device.h"
typedef struct {
    bool status_valid,feedback_valid,target_valid;
    uint16_t status_word;
    int32_t velocity_raw,target_raw;
    uint32_t status_age_ms,feedback_age_ms,target_age_ms;
} amr_diagnostic_motor_t;
/* Pure view over real source observations. Defaults are not observations.
 * Counters/age remain useful when stale; valid bits require health+freshness.
 * No command, reset or synthetic target substitution. */
uint32_t amr_diagnostics_age(bool seen,amr_time_us_t stamp,amr_time_us_t now);
void amr_diagnostics_motor(const amr_motor_status_t *motor,amr_time_us_t now,amr_diagnostic_motor_t *out);
#endif
