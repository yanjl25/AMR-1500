#ifndef AMR_ZERO_RETRY_H
#define AMR_ZERO_RETRY_H
#include "amr_types.h"
typedef struct {
    amr_time_us_t cycle_at, attempt_at;
    bool busy, which;
} amr_zero_retry_t;
bool amr_zero_retry_due(const amr_zero_retry_t *state, amr_time_us_t now, bool force);
void amr_zero_retry_result(amr_zero_retry_t *state, amr_time_us_t now, amr_rc_t rc);
#endif
