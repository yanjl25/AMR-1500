#include "velocity_topics.h"
#include "cmd_snapshot.h"
#include <assert.h>
#include <float.h>
#include <math.h>
#include <stdio.h>

static void ready(amr_time_us_t now){amr_velocity_topics_ready(true,VT_REJECT_NONE,now);}
int main(void)
{
    cmd_snapshot_t chassis;
    amr_mechanism_velocity_t mechanism;
    amr_velocity_channel_status_t stats[2];
    amr_twist_input_t twist={.linear={0.05,0,0},.angular={0,0,0.1}};
    amr_mechanism_input_t axes={.lift_velocity=0.01,.rotate_velocity=1};
    cmd_snapshot_init();amr_velocity_topics_init();
    assert(amr_velocity_topics_twist(&twist,0)==AMR_ERR_NOT_READY);
    amr_velocity_topics_set_online(true);
    assert(amr_velocity_topics_twist(&twist,0)==AMR_ERR_NOT_READY);
    ready(1000);
    assert(amr_velocity_topics_twist(&twist,1000)==AMR_OK);
    assert(amr_velocity_topics_mechanism(&axes,2000)==AMR_OK);
    assert(cmd_snapshot_read_valid(&chassis,500999));
    assert(cmd_snapshot_read_valid(&chassis,800999));
    assert(chassis.chassis.linear==50 && chassis.chassis.angular==100);
    assert(!cmd_snapshot_read_valid(&chassis,801000));
    cmd_snapshot_read(&chassis);
    assert(chassis.chassis.linear==0 && chassis.chassis.angular==0 && !chassis.chassis.enable);
    ready(501000);
    assert(amr_velocity_topics_read(501999,&mechanism));
    assert(mechanism.lift_um_s==10000 && mechanism.rotate_udeg_s==57295779);
    assert(!amr_velocity_topics_read(502000,&mechanism));
    assert(mechanism.lift_um_s==0 && mechanism.rotate_udeg_s==0);
    amr_velocity_topics_status(502000,stats);
    assert(!stats[0].timed_out && !stats[1].timed_out);
    assert(stats[0].rejected==2 && stats[1].rejected==0);
    /* Normal idle accepts a new valid sample; malformed samples cannot
     * refresh the accepted timestamp or change either member of an axis pair. */
    axes.lift_velocity=-0.005;axes.rotate_velocity=-1;
    ready(302000);
    assert(amr_velocity_topics_mechanism(&axes,302000)==AMR_OK);
    axes.rotate_velocity=NAN;
    assert(amr_velocity_topics_mechanism(&axes,303000)==AMR_ERR_PARAM);
    assert(!amr_velocity_topics_read(303000,&mechanism));
    assert(mechanism.lift_um_s==0 && mechanism.rotate_udeg_s==0);
    twist.linear[1]=0.001;
    assert(amr_velocity_topics_twist(&twist,303000)==AMR_OK);
    twist.linear[1]=0;twist.angular[1]=INFINITY;
    assert(amr_velocity_topics_twist(&twist,303000)==AMR_OK);
    twist.linear[0]=NAN;
    assert(amr_velocity_topics_twist(&twist,303000)==AMR_ERR_PARAM);
    twist.angular[1]=0;twist.linear[0]=DBL_MAX;
    assert(amr_velocity_topics_twist(&twist,303000)==AMR_OK);
    twist.linear[0]=1.8;twist.angular[2]=-1;
    assert(amr_velocity_topics_twist(&twist,303000)==AMR_OK);
    assert(cmd_snapshot_read_valid(&chassis,303001));
    assert(chassis.chassis.linear==100 && chassis.chassis.angular==-200);
    axes.lift_velocity=0.1;axes.rotate_velocity=4;
    assert(amr_velocity_topics_mechanism(&axes,303000)==AMR_OK);
    assert(amr_velocity_topics_read(303001,&mechanism));
    assert(mechanism.lift_um_s==10000 && mechanism.rotate_udeg_s==100000000);
    amr_velocity_topics_status(303001,stats);
    assert(stats[0].clamped==2 && stats[1].clamped==1);
    assert(stats[0].last_reject==VT_REJECT_NONFINITE);
    /* Homing/readiness loss and reconnect discard targets, not a delayed queue. */
    amr_velocity_topics_ready(false,VT_REJECT_HOME,304000);
    assert(!cmd_snapshot_read_valid(&chassis,304000));
    assert(!amr_velocity_topics_read(304000,&mechanism));
    ready(304000);assert(!amr_velocity_topics_read(304001,&mechanism));
    assert(amr_velocity_topics_mechanism(&axes,304002)==AMR_OK);
    amr_velocity_topics_set_online(false);amr_velocity_topics_set_online(true);
    ready(305000);assert(!amr_velocity_topics_read(305000,&mechanism));
    /* Exact expiry when the absolute deadline crosses the zero sentinel. */
    const uint32_t start=UINT32_MAX-AMR_TWIST_RX_TIMEOUT_US+1;
    ready(start);assert(amr_velocity_topics_twist(&twist,start)==AMR_OK);
    assert(cmd_snapshot_read_valid(&chassis,UINT32_MAX));
    assert(!cmd_snapshot_read_valid(&chassis,0));
    const uint32_t axis_start=UINT32_MAX-AMR_VELOCITY_RX_TIMEOUT_US+1;
    ready(axis_start);assert(amr_velocity_topics_mechanism(&axes,axis_start)==AMR_OK);
    ready(0);assert(!amr_velocity_topics_read(0,&mechanism));
    amr_velocity_topics_status(0,stats);
    assert(!stats[0].timed_out && !stats[1].timed_out);
    ready(1);assert(amr_velocity_topics_mechanism(&axes,1)==AMR_OK);
    /* A dead owner cannot leave a fresh external target executable. */
    assert(!amr_velocity_topics_read(30001,&mechanism));
    ready(30002);assert(!amr_velocity_topics_read(30002,&mechanism));
    const double linear_cases[]={-.1,0,.1,-DBL_MAX};
    const int expected_linear[]={-100,0,100,-100};
    for(unsigned i=0;i<4;i++){
        twist=(amr_twist_input_t){.linear={linear_cases[i],0,0},.angular={0,0,.2}};
        ready(30003+i);
        assert(amr_velocity_topics_twist(&twist,30003+i)==AMR_OK);
        assert(cmd_snapshot_read_valid(&chassis,30003+i));
        assert(chassis.chassis.linear==expected_linear[i] && chassis.chassis.angular==200);
    }
    /* The axis reader also expires receive-channel bookkeeping. It must not
     * cancel chassis local zero completion at either receive timeout boundary. */
    twist=(amr_twist_input_t){0};ready(1000000);
    assert(amr_velocity_topics_twist(&twist,1000000)==AMR_OK);
    ready(1500000);assert(!amr_velocity_topics_read(1500000,&mechanism));
    assert(cmd_snapshot_read_valid(&chassis,1500000));
    ready(1800000);assert(!amr_velocity_topics_read(1800000,&mechanism));
    assert(cmd_snapshot_read_valid(&chassis,1800000));
    assert(chassis.chassis.linear==0 && chassis.chassis.angular==0);
    assert(cmd_snapshot_read_valid(&chassis,1000000+AMR_CMD_ZERO_STOP_MAX_US-1));
    assert(!cmd_snapshot_read_valid(&chassis,1000000+AMR_CMD_ZERO_STOP_MAX_US));
    cmd_snapshot_force_estop();ready(30003);
    assert(amr_velocity_topics_twist(&twist,30003)!=AMR_OK);
    assert(!cmd_snapshot_read_valid(&chassis,30003));
    puts("velocity_topics: Twist 800ms / axes 500ms idle stop, ignored components, gates and wrap PASS");
    return 0;
}
