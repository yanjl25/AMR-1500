"""Held-ESTOP board bench: only rejected Lift goals and readonly state queries.
No MotionCommand/LightCommand publishers, reset, cancellation of active goals,
CAN/SDO writes or commissioning overrides. Requires the inhibited v1 firmware.
"""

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
import rclpy
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_sensor_data
from amr_msgs.action import Lift
from amr_msgs.msg import SystemStatus, SafetyState, MechanismState, BatteryState
from action_msgs.msg import GoalStatus
from action_msgs.srv import CancelGoal
from unique_identifier_msgs.msg import UUID
from rosidl_runtime_py.convert import message_to_ordereddict

def main():
    p=argparse.ArgumentParser();p.add_argument('--out',required=True)
    p.add_argument('--duration',type=float,default=60);args=p.parse_args()
    rclpy.init();node=rclpy.create_node('lift_inhibited_board_probe')
    latest={};events=[];subscriptions=[];status_messages=[]
    def callback(name):
        def receive(msg):latest[name]=(time.monotonic(),msg)
        return receive
    for name,kind in [('system_status',SystemStatus),('safety_state',SafetyState),
        ('mechanism_state',MechanismState),('battery_state',BatteryState)]:
        subscriptions.append(node.create_subscription(kind,name,callback(name),qos_profile_sensor_data))
    client=ActionClient(node,Lift,'lift')
    def event(name,**fields):
        value=dict(event=name,at=time.monotonic(),**fields);events.append(value);print(json.dumps(value),flush=True)
    def spin(duration):
        deadline=time.monotonic()+duration
        while time.monotonic()<deadline:rclpy.spin_once(node,timeout_sec=0.05)
    def check():
        assert all(name in latest for name in ('system_status','safety_state','mechanism_state','battery_state')),'State topic missing'
        assert all(time.monotonic()-entry[0]<3 for entry in latest.values()),'Stale state stream'
        d=latest['system_status'][1];s=latest['safety_state'][1];m=latest['mechanism_state'][1]
        assert s.data_valid and (s.di_bits&0x80) and (s.safety_latches&1),'Held ESTOP not verified'
        assert d.velocity_valid and d.left_mm_s==0 and d.right_mm_s==0,'Wheels not confirmed stationary'
        assert m.lift_status_valid and m.rotate_status_valid and m.lift_state==1 and m.rotate_state==1,'Mechanisms not confirmed stationary'
    def wait(future):
        deadline=time.monotonic()+5
        while not future.done() and time.monotonic()<deadline:rclpy.spin_once(node,timeout_sec=0.05)
        assert future.done() and future.exception() is None,'ROS request timed out/failed'
        return future.result()
    try:
        assert client.wait_for_server(timeout_sec=15),'Lift Action not discovered'
        spin(5);check();event('preflight_held_estop_and_stationary')
        for seq,op,target in [(1,0,0),(2,1,20)]:
            check();goal=Lift.Goal();goal.operation=op;goal.action_id=seq
            goal.stamp=node.get_clock().now().to_msg();goal.valid_for_ms=1000
            goal.target_height_mm=target;goal.max_speed_um_s=2000;goal.execution_timeout_ms=60000
            handle=wait(client.send_goal_async(goal))
            assert not handle.accepted,'Unexpected acceptance: stop this bench and keep hardware ESTOP held'
            event('goal_rejected',operation=op,action_id=seq,accepted=False)
        result_client=node.create_client(Lift.Impl.GetResultService,'lift/_action/get_result')
        cancel_client=node.create_client(CancelGoal,'lift/_action/cancel_goal')
        assert result_client.wait_for_service(timeout_sec=5) and cancel_client.wait_for_service(timeout_sec=5)
        unknown=UUID(uuid=[91]*16)
        query=Lift.Impl.GetResultService.Request(goal_id=unknown)
        result=wait(result_client.call_async(query));assert result.status==GoalStatus.STATUS_UNKNOWN
        # Unknown UUID only: cannot select/cancel an active goal.
        cancel=CancelGoal.Request();cancel.goal_info.goal_id=unknown
        response=wait(cancel_client.call_async(cancel))
        assert response.return_code==CancelGoal.Response.ERROR_UNKNOWN_GOAL_ID
        event('unknown_result_and_cancel',result_status=result.status,cancel_code=response.return_code)
        deadline=time.monotonic()+args.duration
        while time.monotonic()<deadline:
            spin(1);check()
            status_messages.append({name:message_to_ordereddict(value[1]) for name,value in latest.items()})
        event('readonly_coexistence_passed',samples=len(status_messages))
    finally:
        Path(args.out).write_text(json.dumps(dict(events=events,states=status_messages),ensure_ascii=False,indent=2)+'\n')
        node.destroy_node();rclpy.shutdown()

if __name__=='__main__':main()
