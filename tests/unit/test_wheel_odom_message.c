#include "wheel_odom_message.h"
#include <assert.h>
#include <limits.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
static state_drive_odometry_t pose;
static state_drive_velocity_t velocity;
static amr_wheel_odom_clock_t clock_state;
static amr_wheel_odom_message_t output;
#define EPOCH UINT64_C(1792050000000000000)
static void reset(void)
{
    pose=(state_drive_odometry_t){.x=1200,.y=-500,.yaw=1571,.sampled=true,.continuous=true,
        .stamp=100000,.left_stamp=80000,.right_stamp=90000};
    velocity=(state_drive_velocity_t){.linear=50,.angular=-100,.sampled=true,.converted=true,
        .stamp=100000,.left_stamp=85000,.right_stamp=95000};
    memset(&clock_state,0,sizeof(clock_state));
}
static bool publish(amr_time_us_t now,uint64_t epoch)
{return amr_wheel_odom_message(&pose,&velocity,now,epoch,&clock_state,&output);}
int main(void)
{
    reset();assert(publish(100000,EPOCH));
    assert(fabs(output.x-1.2)<1e-12 && fabs(output.y+.5)<1e-12);
    assert(fabs(output.linear_x-.05)<1e-12 && fabs(output.angular_z+.1)<1e-12);
    assert(fabs(output.qz-sin(.7855))<1e-6 && fabs(output.qw-cos(.7855))<1e-6);
    assert(fabs(output.qz*output.qz+output.qw*output.qw-1.0)<1e-6);
    assert((uint64_t)output.stamp_sec*1000000000u+output.stamp_nanosec==EPOCH);
    /* Same source must not look new merely because the ROS clock advanced. */
    assert(publish(110000,EPOCH+10000000u));assert(output.pose_degraded);
    pose.left_stamp+=20000;pose.right_stamp+=20000;pose.stamp=120000;
    velocity.left_stamp+=20000;velocity.right_stamp+=20000;velocity.stamp=120000;
    assert(publish(120000,EPOCH+20000000u));
    pose.left_stamp+=1000;pose.right_stamp+=1000;
    assert(!publish(121000,EPOCH)); /* time moves backwards */
    reset();pose.continuous=false;assert(publish(100000,EPOCH));assert(output.pose_degraded || !output.twist_valid);
    reset();velocity.converted=false;assert(publish(100000,EPOCH));assert(output.pose_degraded || !output.twist_valid);
    reset();assert(!publish(100000,0));
    reset();assert(publish(180000,EPOCH));assert(!output.pose_valid && output.twist_valid); /* Independent deadlines. */
    reset();assert(publish(200000,EPOCH));assert(!output.pose_valid && !output.twist_valid);
    assert(output.linear_x==0 && output.angular_z==0 && output.pose_degraded);
    reset();velocity.left_stamp=0;assert(publish(100000,EPOCH));assert(output.pose_degraded || !output.twist_valid);
    reset();pose.left_stamp=100001;assert(publish(100000,EPOCH));assert(output.pose_degraded || !output.twist_valid);
    reset();pose.left_stamp=50000;assert(publish(100000,EPOCH));assert(output.pose_degraded || !output.twist_valid); /* pair skew >30ms */
    reset();assert(publish(100000,1));
    reset();assert(!publish(100000,((uint64_t)INT32_MAX+1u)*1000000000u+20000000u));
    reset();pose.yaw=-3141;assert(publish(100000,EPOCH));
    assert(output.qz<-.999 && output.qw>0);
    reset();pose.yaw=0;assert(publish(100000,EPOCH));assert(output.qz==0 && output.qw==1);
    reset();pose.left_stamp=UINT32_MAX-19999u;pose.right_stamp=UINT32_MAX-9999u;
    pose.stamp=velocity.stamp=0;velocity.left_stamp=pose.left_stamp;velocity.right_stamp=pose.right_stamp;
    assert(publish(0,EPOCH)); /* monotonic 32-bit us wrap */
    assert((uint64_t)output.stamp_sec*1000000000u+output.stamp_nanosec==EPOCH);
    assert(!amr_wheel_odom_message(NULL,&velocity,0,EPOCH,&clock_state,&output));
    uint32_t deadline=1000u;
    assert(!amr_wheel_odom_due(1019u,&deadline,20u));
    assert(amr_wheel_odom_due(1025u,&deadline,20u) && deadline==1020u);
    assert(amr_wheel_odom_due(1040u,&deadline,20u) && deadline==1040u);
    assert(amr_wheel_odom_due(1115u,&deadline,20u) && deadline==1100u);
    assert(!amr_wheel_odom_due(1115u,&deadline,20u));
    deadline=UINT32_MAX-9u;
    assert(amr_wheel_odom_due(10u,&deadline,20u) && deadline==10u);
    puts("wheel odometry: SI, quaternion, sample epoch, duplicate/invalid suppression, deadlines, clock reversal and wrap passed");
    return 0;
}
