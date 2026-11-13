"""Passive ROS state feed for the separate local jog controller. No publishers."""

# Resolve both the grouped repository layout and flat exported tool bundles.
from pathlib import Path as _AMR_ToolPath
import sys as _AMR_tool_sys
_AMR_TOOLS_DIR = _AMR_ToolPath(__file__).resolve().parent
if (_AMR_TOOLS_DIR.parent / '_tool_entry.py').is_file():
    _AMR_TOOLS_DIR = _AMR_TOOLS_DIR.parent
if str(_AMR_TOOLS_DIR) not in _AMR_tool_sys.path:
    _AMR_tool_sys.path.insert(0, str(_AMR_TOOLS_DIR))

import argparse,json,time
from pathlib import Path
def publish_state(path,packet):
    temporary=path.with_suffix('.tmp')
    temporary.write_text(json.dumps(packet)+'\n',encoding='utf-8')
    # A Windows reader briefly blocks rename over the WSL shared filesystem.
    # Retry only 50ms; persistent failure still exits and stale-state guards stop.
    for attempt in range(11):
        try:
            temporary.replace(path)
            return
        except PermissionError:
            if attempt==10:raise
            time.sleep(.005)

def main():
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from rosidl_runtime_py.convert import message_to_ordereddict
    from amr_msgs.msg import SystemStatus, SafetyState, MechanismState, BatteryState
    parser=argparse.ArgumentParser();parser.add_argument('--out',type=Path,required=True)
    parser.add_argument('--duration',type=float,default=180);args=parser.parse_args()
    args.out.parent.mkdir(parents=True,exist_ok=True)
    rclpy.init();node=rclpy.create_node('lift_jog_passive_observer');latest={};subs=[]
    for name,topic,kind in [('drive','system_status',SystemStatus),('safety','safety_state',SafetyState),('mechanism','mechanism_state',MechanismState),('battery','battery_state',BatteryState),('system','system_status',SystemStatus)]:
        def receive(msg,name=name):latest[name]=dict(at=time.time(),data=message_to_ordereddict(msg))
        subs.append(node.create_subscription(kind,topic,receive,qos_profile_sensor_data))
    try:
        end=time.monotonic()+args.duration;last=0
        while time.monotonic()<end:
            rclpy.spin_once(node,timeout_sec=.03)
            if time.monotonic()-last>=.1:
                publish_state(args.out,dict(at=time.time(),states=latest));last=time.monotonic()
    finally:node.destroy_node();rclpy.shutdown()
if __name__=='__main__':main()
