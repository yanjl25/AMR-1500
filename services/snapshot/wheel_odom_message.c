#include "wheel_odom_message.h"
#include "drive_odometry.h"
#include "drive_status.h"
#include <limits.h>
#include <math.h>
#include <string.h>
bool amr_wheel_odom_message(const state_drive_odometry_t *pose,
    const state_drive_velocity_t *velocity,amr_time_us_t now,uint64_t epoch_ns,
    amr_wheel_odom_clock_t *clock,amr_wheel_odom_message_t *out)
{
    if(out==NULL){return false;}
    memset(out,0,sizeof(*out));
    if(clock==NULL || pose==NULL || velocity==NULL || epoch_ns==0){return false;}
    /* Position integration consumes two samples. Stamp their older member;
     * the pair skew is already limited to 30ms in the odometry producer. */
    const uint32_t left_age=amr_time_diff(now,pose->left_stamp);
    const uint32_t right_age=amr_time_diff(now,pose->right_stamp);
    out->pose_valid=amr_drive_odom_valid(pose,now) &&
        (left_age>right_age?left_age-right_age:right_age-left_age)<=30000u;
    out->twist_valid=amr_drive_status_valid(velocity,now);
    const bool repeated=clock->have_pair && clock->last_left==pose->left_stamp &&
        clock->last_right==pose->right_stamp;
    out->pose_degraded=!out->pose_valid || pose->fault!=0u || repeated;
    /* Header is estimate publication time, not a fabricated encoder sample.
     * Repeated/missing samples keep their original age and inflated covariance. */
    const uint64_t stamp=epoch_ns;
    if(stamp<=clock->last_stamp_ns || stamp/1000000000u>INT32_MAX){return false;}
    out->stamp_sec=(int32_t)(stamp/1000000000u);
    out->stamp_nanosec=(uint32_t)(stamp%1000000000u);
    out->x=(double)pose->x/1000.0;out->y=(double)pose->y/1000.0;
    const float half_yaw=(float)pose->yaw*0.0005f;
    out->qz=(double)sinf(half_yaw);out->qw=(double)cosf(half_yaw);
    out->linear_x=out->twist_valid?(double)velocity->linear/1000.0:0;
    out->angular_z=out->twist_valid?(double)velocity->angular/1000.0:0;
    clock->last_stamp_ns=stamp;
    clock->last_left=pose->left_stamp;clock->last_right=pose->right_stamp;
    clock->have_pair=true;
    return true;
}
bool amr_wheel_odom_due(uint32_t now,uint32_t *last,uint32_t period)
{
    if(last==NULL || period==0u){return false;}
    const uint32_t elapsed=now-*last;
    if(elapsed<period){return false;}
    *last+=(elapsed/period)*period; /* skip missed slots, never emit a burst */
    return true;
}
