#include "zero_retry.h"
bool amr_zero_retry_due(const amr_zero_retry_t *s, amr_time_us_t now, bool force)
{
    if (s == NULL) { return false; }
    if (s->busy) { return amr_time_diff(now, s->attempt_at) >= 10000u; }
    return force || amr_time_diff(now, s->cycle_at) >= 100000u;
}
void amr_zero_retry_result(amr_zero_retry_t *s, amr_time_us_t now, amr_rc_t rc)
{
    if (s == NULL) { return; }
    s->attempt_at = now;
    s->busy = rc == AMR_ERR_BUSY;
    if (!s->busy) {
        s->cycle_at = now;
        s->which = !s->which;
    }
}
