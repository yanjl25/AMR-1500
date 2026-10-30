#ifndef AMR_WHEEL_ODOM_MESSAGE_H
#define AMR_WHEEL_ODOM_MESSAGE_H
#include "state_snapshot.h"
/* Pure projection for nav_msgs/Odometry. Input stays in existing mm/mrad;
 * output is SI in the startup odom frame, twist in the body frame. */
typedef struct {
    int32_t stamp_sec;
    uint32_t stamp_nanosec;
    double x,y,qz,qw,linear_x,angular_z;
    bool pose_valid,twist_valid,pose_degraded;
} amr_wheel_odom_message_t;
typedef struct {
    uint64_t last_stamp_ns;
    amr_time_us_t last_left,last_right;
    bool have_pair;
} amr_wheel_odom_clock_t;
/* Periodic estimate/heartbeat. Invalid held pose/zero twist must carry large
 * covariance; source ages and sticky gap fault remain in SystemStatus. */
bool amr_wheel_odom_message(const state_drive_odometry_t *pose,
    const state_drive_velocity_t *velocity,amr_time_us_t now,uint64_t epoch_ns,
    amr_wheel_odom_clock_t *clock,amr_wheel_odom_message_t *out);
bool amr_wheel_odom_due(uint32_t now,uint32_t *last,uint32_t period);
#endif
