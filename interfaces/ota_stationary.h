#ifndef AMR_OTA_STATIONARY_H
#define AMR_OTA_STATIONARY_H
#include "startup_supervisor.h"
#include "state_snapshot.h"
#include "motor_device.h"
#include "chassis_control.h"
#include "mechanism_action.h"
typedef struct {
    int32_t raw[AMR_MOTOR_ROLE_COUNT];
    bool valid;
} amr_ota_speed_limits_t;

/* Compute inclusive raw limits from measured vehicle calibration before task start. */
bool amr_ota_speed_limits_init(amr_ota_speed_limits_t *, const amr_chassis_params_t *,
    const mechanism_action_scale_t *lift, const mechanism_action_scale_t *rotate);
/* First failing predicate, evaluated using exactly the caller's snapshots and
 * now. RAM diagnostics only, not a wire ABI. axis==UINT32_MAX for global checks.
 * OK does not replace the TCP gate's separate stable/cache/lease conditions. */
typedef enum {
    AMR_OTA_STILL_OK=0, AMR_OTA_STILL_ARGUMENT, AMR_OTA_STILL_DISABLED,
    AMR_OTA_STILL_READONLY, AMR_OTA_STILL_NO_SAMPLE, AMR_OTA_STILL_PERMITS,
    AMR_OTA_STILL_SUPERVISOR_FUTURE, AMR_OTA_STILL_SUPERVISOR_STALE,
    AMR_OTA_STILL_SAFETY_INVALID, AMR_OTA_STILL_ESTOP,
    AMR_OTA_STILL_MOTOR_STATUS, AMR_OTA_STILL_MOTOR_FEEDBACK,
    AMR_OTA_STILL_TPDO_NONZERO, AMR_OTA_STILL_SDO_NONZERO,
    AMR_OTA_STILL_MOTOR_FAULT, AMR_OTA_STILL_TARGET_UNSEEN,
    AMR_OTA_STILL_TARGET_NONZERO, AMR_OTA_STILL_TARGET_FUTURE
} amr_ota_stationary_reason_t;
typedef struct { uint32_t reason,axis; } amr_ota_stationary_result_t;
/* Experimental maintenance admission only. No actuator/reset/safety changes.
 * Caller snapshots all sources first, then samples now. Strict measured zero
 * on all four axes; stale/default zero is never accepted. Walk axes accept
 * fresh TPDO or polled SDO actual speed; any fresh nonzero source rejects.
 * Mechanisms require TPDO; command targets never substitute actual speed. */
bool amr_ota_stationary(const amr_startup_status_t *,const state_safety_t *,
                        const amr_motor_status_t motors[4],amr_time_us_t now);
/* QUERY-only normal-motion build: still requires ESTOP latch, zero permits,
 * fresh actual zero and observed zero targets. Never authorizes Flash writes. */
bool amr_ota_query_stationary(const amr_startup_status_t *,const state_safety_t *,
                        const amr_motor_status_t motors[4],amr_time_us_t now);
/* Same predicate/order and limits as query_stationary; optional output, no IO.
 * Reentrant with stable caller-owned snapshots and a distinct output object;
 * no locking, borrowed pointers are not retained. Does not acquire new data. */
bool amr_ota_query_stationary_reason(const amr_startup_status_t *,const state_safety_t *,
    const amr_motor_status_t motors[4],amr_time_us_t now,amr_ota_stationary_result_t *);
bool amr_ota_stationary_with_limits(const amr_startup_status_t *,const state_safety_t *,
    const amr_motor_status_t motors[4],amr_time_us_t now,const amr_ota_speed_limits_t *,
    amr_ota_stationary_result_t *);
#endif
