"""Subscriptions only: no ActionClient, publishers, Goal or Cancel."""
import json,sys,time
from pathlib import Path
sys.path.insert(0,'/amr/firmware/tools')
import rclpy
from rclpy.qos import qos_profile_sensor_data
from rosidl_runtime_py.convert import message_to_ordereddict as convert
from amr_msgs.msg import SystemStatus,SafetyState,MechanismState,BatteryState
from rotate_drop_guard import reconnect_states
out=Path('/amr/docs/rotate-action-captures/20261019/drop-02/reconnect.json');assert not out.exists()
request=json.loads((out.parent/'handoff.json').read_text());latest={};subs=[];samples=[];error=None
rclpy.init();node=rclpy.create_node('rotate_reconnect_readonly')
for key,topic,kind in [('drive','system_status',SystemStatus),('system','system_status',SystemStatus),
    ('safety','safety_state',SafetyState),('mechanism','mechanism_state',MechanismState),('battery','battery_state',BatteryState)]:
    def receive(msg,key=key):latest[key]=(time.monotonic(),convert(msg))
    subs.append(node.create_subscription(kind,topic,receive,qos_profile_sensor_data))
try:
    until=time.monotonic()+25
    while len(latest)<5 and time.monotonic()<until:rclpy.spin_once(node,timeout_sec=.05)
    for index in range(15):
        until=time.monotonic()+1
        while time.monotonic()<until:rclpy.spin_once(node,timeout_sec=.05)
        reconnect_states(latest,time.monotonic(),request['states']['system'])
        samples.append(dict(wall_time=time.time(),states={k:v[1] for k,v in latest.items()}))
except BaseException as exc:error=type(exc).__name__+': '+str(exc)
finally:
    out.write_text(json.dumps(dict(passed=error is None,error=error,samples=samples),ensure_ascii=False,indent=2)+'\n',encoding='utf-8')
    node.destroy_node();rclpy.shutdown()
if error:raise SystemExit(error)
print('PASS: reconnect subscriptions only; 15 seconds stationary, reference invalid')
