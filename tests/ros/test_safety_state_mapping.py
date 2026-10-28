"""Compile the actual firmware mapper against generated Humble message fields.

One-hot inputs verify wiring names, current inputs versus latches, direction
mapping, and freshness. No ROS publishers or hardware access are created.
"""
from pathlib import Path
import subprocess
import tempfile

root = Path(__file__).resolve().parents[2]
source = (root / 'app/microros_task.c').read_text(encoding='utf-8')
mapper = source.split('static void fill_safety_state(', 1)[1].split('\n#endif', 1)[0]
prefix = subprocess.check_output(['ros2', 'pkg', 'prefix', 'amr_msgs'], text=True).strip()
code = '''
#include <assert.h>
#include <string.h>
#include "safety_status.h"
#include <amr_msgs/msg/detail/safety_state__struct.h>
static amr_msgs__msg__SafetyState s_safety_state;
static uint32_t xTaskGetTickCount(void) { return 1234; }
static void fill_safety_state(''' + mapper + '''
int main(void)
{
    state_safety_t s={.sampled=true,.io_valid=true,.stamp=1000};
    bool *inputs[]={&s_safety_state.lift_upper_active,&s_safety_state.lift_lower_active,
        &s_safety_state.rotate_zero_active,&s_safety_state.reset_button_pressed,
        &s_safety_state.bumper_front_active,&s_safety_state.bumper_rear_active,
        &s_safety_state.input_in12_active,&s_safety_state.estop_pressed};
    bool *outputs[]={&s_safety_state.output_out00_enabled,&s_safety_state.output_out01_enabled,
        &s_safety_state.output_out02_enabled,&s_safety_state.output_out03_enabled,
        &s_safety_state.output_out04_enabled,&s_safety_state.output_out05_enabled,
        &s_safety_state.output_out06_enabled,&s_safety_state.output_out07_enabled};
    bool *directions[]={&s_safety_state.chassis_forward_blocked,&s_safety_state.chassis_reverse_blocked,
        &s_safety_state.chassis_cw_blocked,&s_safety_state.chassis_ccw_blocked,
        &s_safety_state.lift_up_blocked,&s_safety_state.lift_down_blocked,
        &s_safety_state.rotate_cw_blocked,&s_safety_state.rotate_ccw_blocked};
    for(unsigned bit=0;bit<8;bit++) {
        s.di_bits=s.do_bits=s.blocked_directions=(uint16_t)(1u<<bit);
        fill_safety_state(&s,1000);
        assert(s_safety_state.data_valid && s_safety_state.uptime_ms==1234);
        for(unsigned i=0;i<8;i++) {
            assert(*inputs[i]==(i==bit)); assert(*outputs[i]==(i==bit));
            assert(*directions[i]==(i==bit));
        }
    }
    bool *latches[]={&s.estop,&s.bumper_front,&s.bumper_rear,&s.bms_offline,&s.low_battery};
    bool *reported[]={&s_safety_state.estop_latched,&s_safety_state.bumper_front_latched,
        &s_safety_state.bumper_rear_latched,&s_safety_state.bms_offline_latched,
        &s_safety_state.low_battery_latched};
    s.di_bits=s.do_bits=s.blocked_directions=0;
    for(unsigned bit=0;bit<5;bit++) {
        for(unsigned i=0;i<5;i++) { *latches[i]=(i==bit); }
        fill_safety_state(&s,1000);
        for(unsigned i=0;i<5;i++) { assert(*reported[i]==(i==bit)); }
        assert(!s_safety_state.estop_pressed);
    }
    fill_safety_state(&s,101000); assert(!s_safety_state.data_valid);
    fill_safety_state(&s,100999); assert(s_safety_state.data_valid);
    s.io_valid=false; fill_safety_state(&s,1000); assert(!s_safety_state.data_valid);
    return 0;
}
'''
with tempfile.TemporaryDirectory(prefix='amr-safety-mapping-') as tmp:
    path = Path(tmp)
    (path / 'mapping.c').write_text(code, encoding='utf-8')
    subprocess.run(['cc', '-std=c11', '-Wall', '-Wextra', '-Werror', '-ffunction-sections',
                    '-I' + str(root / 'interfaces'), '-I' + prefix + '/include/amr_msgs',
                    '-I/opt/ros/humble/include/rosidl_runtime_c',
                    str(path / 'mapping.c'), str(root / 'services/safety/safety_status.c'),
                    '-Wl,--gc-sections', '-o', str(path / 'mapping')], check=True)
    subprocess.run([str(path / 'mapping')], check=True)
print('SafetyState firmware mapping: 8 inputs, 8 outputs, 8 directions, 5 latches, freshness PASS')
