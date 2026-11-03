#include "../../config/velocity_topic_config.h"
#include "chassis_control.h"
#include "velocity_topics.h"
#include "cmd_snapshot.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

int main(void)
{
    assert(AMR_VT_CHASSIS_MM_S == 1000);
    assert(AMR_CHASSIS_MAX_LINEAR_MM_S == 1000);
    cmd_snapshot_init();
    amr_velocity_topics_init();
    amr_velocity_topics_set_online(true);
    amr_velocity_topics_ready(true,VT_REJECT_NONE,1000);
    const double inputs[]={0.02,-0.02,0.5,-0.5,1.0,-1.0,1.5};
    const int32_t expected[]={20,-20,500,-500,1000,-1000,1000};
    for(unsigned i=0;i<sizeof(inputs)/sizeof(inputs[0]);i++){
        const amr_twist_input_t input={.linear={inputs[i],0,0},.angular={0,0,0}};
        cmd_snapshot_t snapshot;
        assert(amr_velocity_topics_twist(&input,1000)==AMR_OK);
        assert(cmd_snapshot_read_valid(&snapshot,1001));
        assert(snapshot.chassis.linear==expected[i]);
    }
    cmd_snapshot_t expired;
    assert(cmd_snapshot_read_valid(&expired,800999));
    assert(!cmd_snapshot_read_valid(&expired,801000));
    amr_chassis_init();
    const amr_chassis_params_t p = {.wheel_radius=100, .track_width=785,
        .gear_num=227, .gear_den=100, .measured=true};
    assert(amr_chassis_set_params(&p)==AMR_OK);
    cmd_chassis_t c={.linear=1000,.angular=0,.enable=true,.mode=CMD_MODE_VELOCITY};
    int32_t full[2], half[2], excess[2];
    assert(amr_chassis_twist_to_drive(&c,full)==AMR_OK);
    c.linear=500;assert(amr_chassis_twist_to_drive(&c,half)==AMR_OK);
    assert(full[0]<0 && full[1]>0 && full[0]==-full[1]);
    assert(full[1]>=2*half[1] && full[1]<=2*half[1]+1);
    c.linear=1500;assert(amr_chassis_twist_to_drive(&c,excess)==AMR_OK);
    assert(memcmp(full,excess,sizeof(full))==0);
    puts("Raised-only 1m/s profile: chassis conversion is not clipped to 0.1m/s; 1.5m/s bounded");
    return 0;
}
