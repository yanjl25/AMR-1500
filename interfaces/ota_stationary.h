#ifndef AMR_OTA_STATIONARY_H
#define AMR_OTA_STATIONARY_H
#include "startup_supervisor.h"
#include "state_snapshot.h"
#include "motor_device.h"
/* Experimental maintenance admission only. No actuator/reset/safety changes.
 * Caller snapshots all sources first, then samples now. Strict measured zero
 * on all four axes; stale/default zero is never accepted. */
bool amr_ota_stationary(const amr_startup_status_t *,const state_safety_t *,
                        const amr_motor_status_t motors[4],amr_time_us_t now);
#endif
