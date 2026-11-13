#include "../../config/velocity_topic_config.h"
#include "../../config/lift_vehicle_config.h"
#include "../../config/rotate_config.h"
#include "chassis_control.h"
#include "velocity_topics.h"
#include "cmd_snapshot.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

int main(void)
{
    mechanism_action_t lift;
    rotate_action_t rotate;
    assert(amr_mechanism_action_init(&lift,MECHANISM_LIFT,&amr_lift_config.action,1,0)==AMR_OK);
    assert(amr_rotate_action_init(&rotate,&amr_rotate_config.action,1,0)==AMR_OK);
    assert(lift.config.max_speed==20000 && rotate.config.max_speed==180000000);
    assert(lift.config.max_feedback_speed==30000 && rotate.config.max_feedback_speed==216000000);
    assert(lift.config.home_fast_speed==5000 && rotate.config.scan_speed==5000000);
    assert(lift.config.home_fine_speed==500 && lift.config.home_exit_speed==500);
    cmd_snapshot_init();amr_velocity_topics_init();amr_velocity_topics_set_online(true);
    amr_velocity_topics_ready(true,VT_REJECT_NONE,1000);
    amr_chassis_init();
    const amr_chassis_params_t p={.wheel_radius=100,.track_width=785,
        .gear_num=227,.gear_den=100,.measured=true};
    assert(amr_chassis_set_params(&p)==AMR_OK);
    for(int sign=-1;sign<=1;sign+=2){
        const amr_twist_input_t input={.linear={sign*2.5,0,0},.angular={0,0,sign*.8}};
        cmd_snapshot_t snapshot;
        assert(amr_velocity_topics_twist(&input,1000)==AMR_OK);
        assert(cmd_snapshot_read_valid(&snapshot,1001));
        assert(snapshot.chassis.linear==sign*2000 && snapshot.chassis.angular==sign*500);
        int32_t nominal[2],excess[2];
        assert(amr_chassis_twist_to_drive(&snapshot.chassis,nominal)==AMR_OK);
        snapshot.chassis.linear=sign*2500;snapshot.chassis.angular=sign*800;
        assert(amr_chassis_twist_to_drive(&snapshot.chassis,excess)==AMR_OK);
        assert(memcmp(nominal,excess,sizeof(nominal))==0);
        assert((sign>0 && nominal[0]<0 && nominal[1]>0) ||
               (sign<0 && nominal[0]>0 && nominal[1]<0));
        const amr_mechanism_input_t input_axes={.lift_velocity=sign*.03,.rotate_velocity=sign*4.0};
        amr_mechanism_velocity_t axes;
        assert(amr_velocity_topics_mechanism(&input_axes,1000)==AMR_OK);
        assert(amr_velocity_topics_read(1001,&axes));
        assert(axes.lift_um_s==sign*20000 && axes.rotate_udeg_s==sign*180000000);
    }
    amr_mechanism_velocity_t idle;
    assert(!amr_velocity_topics_read(301000,&idle));
    assert(idle.lift_um_s==0 && idle.rotate_udeg_s==0);
    puts("RK operating ceilings: +/-2m/s, +/-0.5rad/s, +/-20mm/s, +/-180deg/s; idle stop preserved");
    return 0;
}
