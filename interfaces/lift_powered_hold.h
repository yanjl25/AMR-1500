#ifndef AMR_LIFT_POWERED_HOLD_H
#define AMR_LIFT_POWERED_HOLD_H
#include "motor_device.h"

/* Position stability with the servo enabled. Never proves brake closure,
 * loaded holding, disabled holding or power-loss holding. No actuator writes. */
typedef enum { LIFT_HOLD_UNSPECIFIED, LIFT_HOLD_POWERED_POSITION,
    LIFT_HOLD_MECHANICAL_VERIFIED } lift_holding_kind_t;
typedef struct {
    uint32_t feedback_ttl_us, status_ttl_us, settle_us;
    int32_t max_position_span_counts;
} lift_powered_hold_config_t;
typedef struct {
    bool inputs_valid, observed;
    uint32_t boot_generation;
    amr_time_us_t stamp, stable_since;
    int32_t position_min, position_max;
} lift_powered_hold_status_t;
typedef struct {
    lift_powered_hold_config_t config;
    lift_powered_hold_status_t status;
    bool configured, stable, have_step, causal_matured, settled;
    amr_time_us_t stop_at, last_step, last_feedback, causal_at;
} lift_powered_hold_t;
amr_rc_t amr_lift_powered_hold_init(lift_powered_hold_t *ctx,
    const lift_powered_hold_config_t *config);
void amr_lift_powered_hold_step(lift_powered_hold_t *ctx,
    const amr_motor_status_t *motor, uint32_t boot_generation,
    amr_time_us_t stop_at, amr_time_us_t now, lift_powered_hold_status_t *out);
/* For independent OTA observers. Keep one fixed limit per observer. */
void amr_lift_powered_hold_step_with_speed_limit(lift_powered_hold_t *ctx,
    const amr_motor_status_t *motor, uint32_t boot_generation,
    amr_time_us_t stop_at, amr_time_us_t now, int32_t max_abs_raw_speed,
    lift_powered_hold_status_t *out);
#endif
