#include <assert.h>
#include <stdio.h>
#include "../../control/chassis/planar_odometry.c"
#include "../../services/snapshot/drive_odometry.c"
#include "../../app/odom_gap_bench.c"
int32_t amr_chassis_side_sign(unsigned side){return side==0u?-1:1;}
static const amr_chassis_params_t params={.wheel_radius=100,.track_width=785,.gear_num=227,.gear_den=100,.measured=true};
int main(void)
{
    amr_drive_odometry_t c={0};state_drive_odometry_t p={0};
    amr_odom_gap_bench_t b={0};
    amr_motor_status_t left={.online=true,.state=AMR_MOTOR_ST_READY,.position_sdo_seen=true,.position_sdo=-100},right=left;
    right.position_sdo=200;
    /* Startup before position readiness must wait, not permanently abort. */
    amr_odom_gap_bench_input(&b,&left,1000u,false,&p);assert(b.state==0u);
    for(uint32_t now=1000000u;now<=77000000u;now+=10000u){
        left.last_position_sdo=right.last_position_sdo=left.last_alive=right.last_alive=now;
        amr_motor_status_t copy=left;
        amr_odom_gap_bench_input(&b,&copy,now,true,&p);
        assert(left.last_position_sdo==now); /* no writes to real feedback */
        amr_drive_odom_capture(&c,&copy,&right,&params,now,&p);
        amr_odom_gap_bench_observe(&b,&p,now);
        if(b.state==2u && now-b.gap_at>=100000u){assert(!amr_drive_odom_valid(&p,now));}
        if(b.state==3u || b.state==4u){
            assert(p.fault==6u);
            if(now-b.resume_at>=220000u){assert(p.continuous);}
        }
    }
    assert(b.state==4u && b.gap_ticks==500u && b.restored_ticks==1001u);
    assert(b.invalid_at>=b.gap_at && b.invalid_at-b.gap_at<=100000u);
    assert(b.resume_at-b.gap_at==5000000u && b.done_at-b.resume_at==10000000u);
    assert(b.invalid_gap_ticks>0 && b.unexpected_valid_ticks==0u);
    assert(b.before_x==b.after_x && b.before_y==b.after_y && b.before_yaw==b.after_yaw);
    assert(c.first_fault.valid && c.recoveries==1u);
    /* Fresh production context after reset establishes a new origin normally. */
    c=(amr_drive_odometry_t){0};
    for(uint32_t now=80000000u;now<=80300000u;now+=10000u){
        left.last_position_sdo=right.last_position_sdo=left.last_alive=right.last_alive=now;
        amr_drive_odom_capture(&c,&left,&right,&params,now,&p);
    }
    assert(amr_drive_odom_valid(&p,80300000u) && p.fault==0u && p.x==0);
    b=(amr_odom_gap_bench_t){0};
    amr_odom_gap_bench_input(&b,&left,80300000u,false,&p);
    assert(b.state==5u && b.abort_code==1u && b.gap_ticks==0u);
    /* Loss of held ESTOP after arming aborts once; no later reinjection. */
    b=(amr_odom_gap_bench_t){0};
    amr_odom_gap_bench_input(&b,&left,80300000u,true,&p);assert(b.state==1u);
    amr_odom_gap_bench_input(&b,&left,80300001u,false,&p);assert(b.state==5u);
    amr_odom_gap_bench_input(&b,&left,140300000u,true,&p);assert(b.state==5u && b.gap_ticks==0u);
    puts("PASS: bounded gap, retained fault evidence, stable rebase, preserved pose, safety abort");
    return 0;
}
