#ifndef AMR_LIFT_HEIGHT_MAP_H
#define AMR_LIFT_HEIGHT_MAP_H
#include "amr_types.h"
#define AMR_LIFT_HEIGHT_POINTS 8u
/* x is the nominal encoder coordinate (um), NOT measured vertical height.
 * Zero is re-established by HOME; no ground/chassis height belongs here. */
typedef struct {int64_t encoder_um,height_um;} lift_height_point_t;
typedef struct {
    uint8_t count;
    int64_t negative_encoder_margin;
    lift_height_point_t points[AMR_LIFT_HEIGHT_POINTS];
} lift_height_map_t;
bool amr_lift_height_map_valid(const lift_height_map_t *map);
amr_rc_t amr_lift_height_forward(const lift_height_map_t *map,int64_t encoder_um,int64_t *height_um);
amr_rc_t amr_lift_height_inverse(const lift_height_map_t *map,int64_t height_um,int64_t *encoder_um);
amr_rc_t amr_lift_height_velocity(const lift_height_map_t *map,int64_t encoder_um,
                                int64_t encoder_um_s,int64_t *height_um_s);
/* Conservative output bound uses the largest gain across ALL segments.
 * This avoids a motor-speed jump at a table knot. max_speed is an upper
 * bound, not a promise of constant vertical speed in every segment. */
amr_rc_t amr_lift_height_safe_output(const lift_height_map_t *map,int64_t height_um_s,int64_t *encoder_um_s);
amr_rc_t amr_lift_height_unhomed_velocity(const lift_height_map_t *map,
                                        int64_t encoder_um_s,int64_t *height_um_s);
#endif
