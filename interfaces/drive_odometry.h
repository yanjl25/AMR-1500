#ifndef AMR_DRIVE_ODOMETRY_H
#define AMR_DRIVE_ODOMETRY_H
#include "motor_device.h"
#include "state_snapshot.h"
#include "planar_odometry.h"
enum {
    AMR_ODOM_DIAG_PARAMS=1u, AMR_ODOM_DIAG_LEFT_INPUT=2u,
    AMR_ODOM_DIAG_RIGHT_INPUT=4u, AMR_ODOM_DIAG_PAIR_SKEW=8u,
    AMR_ODOM_DIAG_PAIR_EXPIRED=16u, AMR_ODOM_DIAG_INTEGRATOR=32u
};
/* CAN task single writer. SWD waits for valid; first payload never overwritten.
 * Diagnostic only: no motor writes, ROS layout change or automatic rebase. */
typedef struct {
    uint32_t reason_mask, fault, updates;
    amr_time_us_t now, previous_stamp[2], selected_stamp[2];
    amr_motor_status_t wheel[2];
    amr_chassis_params_t requested_params;
    bool parameters_valid, paired;
    volatile bool valid;
} amr_drive_odom_first_fault_t;
typedef struct {
    amr_planar_odometry_t pose;
    bool initialized,warming;
    amr_time_us_t ready_since,first_stamp[2];
    amr_drive_odom_first_fault_t first_fault;
    bool recovering;
    amr_time_us_t recovery_since,recovery_stamp[2];
    uint32_t recoveries;
} amr_drive_odometry_t;
void amr_drive_odom_capture(amr_drive_odometry_t *context,const amr_motor_status_t *left,
    const amr_motor_status_t *right,const amr_chassis_params_t *params,amr_time_us_t now,
    state_drive_odometry_t *out);
bool amr_drive_odom_valid(const state_drive_odometry_t *pose,amr_time_us_t now);
#endif
