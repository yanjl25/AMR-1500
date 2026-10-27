"""Held ESTOP reconnect observer: subscriptions only, no ActionClient/commands."""
import json,sys,time
from pathlib import Path
sys.path.insert(0,'/amr/firmware/tools')
import rclpy
from rclpy.qos import qos_profile_sensor_data
from rosidl_runtime_py.convert import message_to_ordereddict as convert
from amr_msgs.msg import SystemStatus,SafetyState,MechanismState,BatteryState
from lift_action_guard import require_fresh_states
from lift_jog_controller import publish_gate
here=Path(__file__).resolve().parent
out=Path('/amr/docs/rotate-action-captures/20261019/reconnect-fast-01');out.mkdir(exist_ok=True)
assert not (out/'observer.json').exists()
latest={};samples=[];subs=[];error=None;began=time.monotonic();first=None
rclpy.init();node=rclpy.create_node('rotate_held_reconnect_diagnostics')
for key,topic,kind in [('drive','system_status',SystemStatus),('system','system_status',SystemStatus),
    ('safety','safety_state',SafetyState),('mechanism','mechanism_state',MechanismState),('battery','battery_state',BatteryState)]:
    def receive(msg,key=key):latest[key]=(time.monotonic(),convert(msg))
    subs.append(node.create_subscription(kind,topic,receive,qos_profile_sensor_data))
try:
    deadline=began+90;last_report=0
    while len(latest)<5 and time.monotonic()<deadline:
        rclpy.spin_once(node,timeout_sec=.05)
        if time.monotonic()-last_report>2:
            status=dict(state='waiting',wall_time=time.time(),elapsed=time.monotonic()-began,
                received=list(latest),publishers={t:node.count_publishers(t) for t in ('system_status','safety_state','mechanism_state','battery_state')})
            publish_gate(here/'status.json',status);print(json.dumps(status),flush=True);last_report=time.monotonic()
    first=time.monotonic()-began
    require_fresh_states(latest,time.monotonic())
    before=json.loads((out/'before.json').read_text())
    for index in range(15):
        until=time.monotonic()+1
        while time.monotonic()<until:rclpy.spin_once(node,timeout_sec=.05)
        require_fresh_states(latest,time.monotonic());row={k:v[1] for k,v in latest.items()}
        d,s,m,b,y=[row[k] for k in ('drive','safety','mechanism','battery','system')]
        assert s['data_valid'] and s['di_bits']&0x80 and not s['di_bits']&0x30 and s['safety_latches']==1 and s['blocked_directions']==255
        assert d['velocity_valid'] and d['left_mm_s']==d['right_mm_s']==0
        assert m['lift_status_valid'] and m['lift_state']==1 and not m['lift_fault_code']
        assert m['rotate_status_valid'] and m['rotate_state']==1 and m['rotate_fault_code']==0
        assert not m['rotate_homed'] and not m['rotate_valid']
        assert b['data_valid'] and b['bms_online'] and not b['charging'] and b['pack_ma']>=0
        assert y['agent_online'] and y['health_valid'] and not y['watchdog_unhealthy_count']
        assert y['accepted_commands']==y['rejected_commands']==0 and y['min_free_heap_bytes']>4096
        assert y['uptime_ms']>=before['now_us']//1000 and y['light_mode']==[3]*4
        samples.append(dict(wall_time=time.time(),states=row))
        publish_gate(here/'status.json',dict(state='observing',wall_time=time.time(),samples=len(samples)))
except BaseException as exc:error=type(exc).__name__+': '+str(exc)
finally:
    (out/'observer.json').write_text(json.dumps(dict(passed=error is None,error=error,first_state_seconds=first,samples=samples),ensure_ascii=False,indent=2)+'\n',encoding='utf-8')
    publish_gate(here/'status.json',dict(state='done' if error is None else 'failed',wall_time=time.time(),error=error))
    node.destroy_node();rclpy.shutdown()
if error:raise SystemExit(error)
print('PASS: held reconnect observed 15 seconds, unhomed, never started HOME, zero motion')
