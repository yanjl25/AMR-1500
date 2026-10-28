#ifndef AMR_DRIVE_ODOMETRY_H
#define AMR_DRIVE_ODOMETRY_H
#include "motor_device.h"
#include "state_snapshot.h"
#include "planar_odometry.h"
typedef struct {
    amr_planar_odometry_t pose;
    bool initialized,warming;
    amr_time_us_t ready_since,first_stamp[2];
} amr_drive_odometry_t;
void amr_drive_odom_capture(amr_drive_odometry_t *context,const amr_motor_status_t *left,
    const amr_motor_status_t *right,const amr_chassis_params_t *params,amr_time_us_t now,
    state_drive_odometry_t *out);
bool amr_drive_odom_valid(const state_drive_odometry_t *pose,amr_time_us_t now);
#endif
