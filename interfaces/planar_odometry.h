#ifndef AMR_PLANAR_ODOMETRY_H
#define AMR_PLANAR_ODOMETRY_H
#include "chassis_control.h"
/* Encoder-only local pose. No commands, motor writes, floating-point interface
 * or automatic recovery after lost continuity. Owner: CANopen task. */
typedef struct {
    amr_chassis_params_t params;
    int32_t position[2];
    amr_time_us_t stamp[2];
    int64_t x_um, y_um;
    int32_t yaw_urad;
    int64_t wheel_remainder[2], x_remainder, y_remainder, theta_remainder;
    int32_t center_remainder;
    uint32_t updates, fault;
    bool baseline, continuous;
} amr_planar_odometry_t;
bool amr_planar_odom_init(amr_planar_odometry_t *odom, const amr_chassis_params_t *params);
bool amr_planar_odom_update(amr_planar_odometry_t *odom, const int32_t position[2],
                            const amr_time_us_t stamp[2]);
void amr_planar_odom_break(amr_planar_odometry_t *odom, uint32_t reason);
#endif
