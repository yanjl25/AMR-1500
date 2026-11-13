#include "../../config/host_command_gate.h"
#include "../../config/lift_config.h"
#include "../../config/rotate_config.h"
#include "chassis_control.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

const lift_runtime_config_t *rk_validated_lift_reference(void);
int main(void)
{
    assert(AMR_HOST_COMMAND_CALLBACK_ENABLED);
    lift_runtime_config_t actual=amr_lift_config;
    lift_runtime_config_t reference=*rk_validated_lift_reference();
    assert(actual.action.home_fast_speed==5000 && reference.action.home_fast_speed==1000);
    reference.action.home_fast_speed=5000; /* Explicit 2026-11-13 user change only. */
    assert(memcmp(actual.action.height_map,reference.action.height_map,
                  sizeof(*actual.action.height_map))==0);
    actual.action.height_map=NULL;reference.action.height_map=NULL;
    assert(memcmp(&actual,&reference,sizeof(actual))==0);
    assert(amr_rotate_config.motion_enabled && !amr_rotate_config.auto_home);
    assert(AMR_CHASSIS_MAX_LINEAR_MM_S==100 && AMR_CHASSIS_MAX_ANGULAR_MRAD_S==200);
    amr_chassis_init();
    const amr_chassis_params_t params={.wheel_radius=100,.track_width=785,
        .gear_num=1000,.gear_den=100,.measured=true};
    assert(amr_chassis_set_params(&params)==AMR_OK);
    cmd_chassis_t cmd={.linear=100,.angular=200,.enable=true,.mode=CMD_MODE_VELOCITY};
    int32_t arc[2],bounded[2],straight[2];
    assert(amr_chassis_twist_to_drive(&cmd,arc)==AMR_OK);
    assert(arc[0]<0 && arc[1]>0 && -arc[0]<arc[1]);
    cmd.linear=800;cmd.angular=2000;
    assert(amr_chassis_twist_to_drive(&cmd,bounded)==AMR_OK);
    assert(memcmp(arc,bounded,sizeof(arc))==0);
    cmd.linear=100;cmd.angular=0;
    assert(amr_chassis_twist_to_drive(&cmd,straight)==AMR_OK);
    assert(straight[0]==-straight[1] && straight[1]>0);
    puts("RK profile: unchanged validated lift parameters; explicit rotation HOME; bounded combined chassis commands");
    return 0;
}
