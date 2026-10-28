#ifndef AMR_LIFT_ENDPOINT_REFERENCE_H
#define AMR_LIFT_ENDPOINT_REFERENCE_H
#include "lift_height_map.h"
/* Session-local encoder references, in the existing normalized encoder um.
 * Immutable map keeps the measured nonlinear shape. Anchors adjust offset and
 * span only; no corrected-height difference is used as measured velocity. */
typedef struct {
    bool lower_valid,upper_valid;
    int64_t lower_encoder,upper_encoder,span_encoder;
    uint32_t updates;
} lift_endpoint_reference_t;
void amr_lift_reference_reset(lift_endpoint_reference_t *reference);
amr_rc_t amr_lift_reference_anchor(const lift_height_map_t *map,
    lift_endpoint_reference_t *reference,bool upper,int64_t encoder,int64_t margin);
amr_rc_t amr_lift_reference_project(const lift_height_map_t *map,
    const lift_endpoint_reference_t *reference,int64_t encoder,int64_t velocity,
    int64_t margin,int64_t *height,int64_t *height_velocity);
amr_rc_t amr_lift_reference_output(const lift_height_map_t *map,
    const lift_endpoint_reference_t *reference,int64_t height_velocity,int64_t *encoder_velocity);
/** Local inverse slope with current endpoint span; bounded overtravel follows
 * the measured end segment. A nearby higher-gain segment is included over the
 * feedback horizon to avoid crossing it at an excessive physical speed. */
amr_rc_t amr_lift_reference_velocity_at(const lift_height_map_t *map,
    const lift_endpoint_reference_t *reference,int64_t encoder,int64_t height_velocity,
    uint32_t feedback_horizon_us,int64_t *encoder_velocity);
#endif
