#include "../../config/function_demo_config.h"
#include "../../config/lift_config.h"
#include "../../config/rotate_config.h"
#include <assert.h>
#include <limits.h>
#include <stdio.h>
int main(void)
{
    assert(amr_demo_velocity_permitted(0,0));
    assert(amr_demo_velocity_permitted(100,0));
    assert(amr_demo_velocity_permitted(-100,0));
    assert(amr_demo_velocity_permitted(0,200));
    assert(!amr_demo_velocity_permitted(101,0));
    assert(!amr_demo_velocity_permitted(0,201));
    assert(!amr_demo_velocity_permitted(1,1));
    assert(!amr_demo_velocity_permitted(INT_MIN,INT_MAX));
    assert(amr_lift_config.action.calibrated && amr_lift_config.action.maximum==72000);
    assert(amr_lift_config.action.limit_reference_enabled);
    assert(amr_lift_config.action.max_speed==10000 && amr_lift_config.action.height_map);
    assert(amr_rotate_config.motion_enabled && amr_rotate_config.action.max_speed>=30000000);
    puts("demo envelope and BOTH calibrated action configurations passed; not a hardware test");
    return 0;
}
