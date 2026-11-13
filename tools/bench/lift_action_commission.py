"""Single local-gated standard Lift goal, EMPTY-LOAD 0..5mm at 500um/s.
No wheel/rotary commands, SWD writes, reset, configuration writes or retries.
"""

# Resolve both the grouped repository layout and flat exported tool bundles.
from pathlib import Path as _AMR_ToolPath
import sys as _AMR_tool_sys
_AMR_TOOLS_DIR = _AMR_ToolPath(__file__).resolve().parent
if (_AMR_TOOLS_DIR.parent / '_tool_entry.py').is_file():
    _AMR_TOOLS_DIR = _AMR_TOOLS_DIR.parent
if str(_AMR_TOOLS_DIR) not in _AMR_tool_sys.path:
    _AMR_tool_sys.path.insert(0, str(_AMR_TOOLS_DIR))

import argparse
import json
import secrets
import time
import uuid
from pathlib import Path
import rclpy
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_sensor_data
from rosidl_runtime_py.convert import message_to_ordereddict
from importlib.util import find_spec
if find_spec('amr_msgs.msg._firmware_diagnostics') is not None:
    raise SystemExit('该工具仅供0.3.0历史Action固件；0.4.0已取消外部Action，请改用正式速度Topic。')
from amr_msgs.action import Lift
from amr_msgs.msg import SystemStatus, SafetyState, MechanismState, BatteryState
from action_msgs.msg import GoalStatus
from action_msgs.srv import CancelGoal
from unique_identifier_msgs.msg import UUID
from lift_action_guard import require_fresh_states

def main():
    p = argparse.ArgumentParser()
    p.add_argument('--operation', choices=['home', 'position', 'cancel'], required=True)
    p.add_argument('--target-mm', type=int, default=0)
    p.add_argument('--action-id', type=int, required=True)
    p.add_argument('--ready-file', required=True)
    p.add_argument('--start-file', required=True)
    p.add_argument('--out', required=True)
    p.add_argument('--start-wait-seconds', type=int, default=120,
                   help='Local button wait only; motion timeout remains 30 seconds')
    p.add_argument('--dry-run', action='store_true')
    args = p.parse_args()
    if not 1 <= args.start_wait_seconds <= 600:
        p.error('start-wait-seconds must be 1..600')
    if not 0 < args.action_id < 2**32 or not 0 <= args.target_mm <= 5:
        p.error('action-id and height outside commissioning bounds')
    if args.operation == 'home' and args.target_mm != 0:
        p.error('HOME requires target 0')
    goal = Lift.Goal(operation=0 if args.operation == 'home' else 1,
        action_id=args.action_id, valid_for_ms=1000, target_height_mm=args.target_mm,
        max_speed_um_s=500, execution_timeout_ms=30000)
    goal_uuid = UUID(uuid=list(uuid.uuid4().bytes))
    goal_uuid_values = [int(value) for value in goal_uuid.uuid]
    if args.dry_run:
        from rclpy.serialization import serialize_message, deserialize_message
        restored = deserialize_message(serialize_message(goal), Lift.Goal)
        assert restored.max_speed_um_s == 500 and restored.target_height_mm == args.target_mm
        # ROS fixed uint8 arrays can contain numpy.uint8, which json rejects.
        assert json.loads(json.dumps(dict(goal_uuid=goal_uuid_values)))['goal_uuid'] == goal_uuid_values
        print('PASS: actual Lift.Goal and UUID JSON serialization; no ROS node or command sent')
        return
    ready, start = Path(args.ready_file), Path(args.start_file)
    if ready.exists() or start.exists() or Path(args.out).exists():
        p.error('unique fresh output/gate paths required; never resume an old trial')
    rclpy.init(); node = rclpy.create_node('lift_empty_load_commission_client')
    client = ActionClient(node, Lift, 'lift')
    latest, events, feedback, samples, subscriptions = {}, [], [], [], []
    handle = None; cancel_sent = False; result_future = None
    goal_sent = False
    cancel_client = node.create_client(CancelGoal, 'lift/_action/cancel_goal')
    def event(name, **data):
        row = dict(event=name, at=time.monotonic(), **data)
        events.append(row); print(json.dumps(row), flush=True)
    def write_gate(state, token, detail):
        temporary = ready.with_suffix('.tmp')
        temporary.write_text(json.dumps(dict(state=state, token=token, detail=detail)), encoding='utf-8')
        last_error = None
        for retry in range(10):
            try:
                temporary.replace(ready); return
            except PermissionError as error:
                last_error = error; time.sleep(.005)
        raise last_error
    for name, kind in [('drive', SystemStatus), ('safety', SafetyState),
                       ('mechanism', MechanismState), ('battery', BatteryState), ('system', SystemStatus)]:
        topic = dict(drive='system_status', safety='safety_state', mechanism='mechanism_state',
                     battery='battery_state', system='system_status')[name]
        def receive(msg, name=name):
            latest[name] = (time.monotonic(), message_to_ordereddict(msg))
        subscriptions.append(node.create_subscription(kind, topic, receive, qos_profile_sensor_data))
    def guard(stationary=False):
        require_fresh_states(latest, time.monotonic())
        d, s, m, b, y = [latest[k][1] for k in ('drive', 'safety', 'mechanism', 'battery', 'system')]
        assert s['data_valid'] and not s['safety_latches'] and not (s['di_bits'] & 0xb0), 'Safety inhibits trial'
        assert d['velocity_valid'] and d['left_mm_s'] == d['right_mm_s'] == 0, 'Wheels not stationary'
        assert m['lift_status_valid'] and m['rotate_status_valid'] and m['rotate_state'] == 1
        assert not m['lift_fault_code'] and not m['rotate_fault_code'] and m['limit_valid_bits'] == 3
        assert b['data_valid'] and b['bms_online'] and y['agent_online'] and y['health_valid'] and not y['watchdog_unhealthy_count']
        if stationary:
            assert m['lift_state'] == 1, 'Lift not stationary'
            if args.operation == 'home':
                assert (m['limit_bits'] & 3) == 2, 'First HOME must start at lower limit'
            else:
                assert m['lift_homed'] and m['lift_valid'], 'POSITION requires a valid home'
                if args.operation == 'cancel':
                    assert abs(m['lift_position_mm']-args.target_mm) >= 1, 'Cancel trial needs travel before cancellation'
    def spin(seconds):
        end = time.monotonic()+seconds
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.02)
    def wait(future, seconds=5, check=True):
        end = time.monotonic()+seconds
        while not future.done() and time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.02)
            if check: guard()
        assert future.done() and future.exception() is None, 'Action RPC timeout/failure'
        return future.result()
    def cancel_once():
        nonlocal cancel_sent
        if goal_sent and not cancel_sent:
            if handle is not None and not handle.accepted:
                return
            if result_future is not None and result_future.done():
                return
            cancel_sent = True
            if handle is not None and handle.accepted:
                future = handle.cancel_goal_async()
            else:
                request = CancelGoal.Request(); request.goal_info.goal_id = goal_uuid
                future = cancel_client.call_async(request)
            reply = wait(future, check=False)
            event('cancel_response', count=len(reply.goals_canceling), code=reply.return_code)
            assert len(reply.goals_canceling) == 1, 'Cancel not accepted; use physical ESTOP'
    error = None; result = None
    try:
        assert client.wait_for_server(timeout_sec=15), 'Lift Action not discovered'
        assert cancel_client.wait_for_service(timeout_sec=5), 'Cancel endpoint unavailable'
        spin(3); guard(stationary=True)
        token = secrets.token_hex(16); deadline = time.monotonic()+args.start_wait_seconds
        clicked = False
        while time.monotonic() < deadline:
            guard(stationary=True)
            write_gate('ready', token, '空载标准Lift Action；速度0.5mm/s，范围0..5mm，不自动重试')
            if start.exists():
                request = json.loads(start.read_text(encoding='utf-8'))
                assert request == dict(token=token, action='start'), 'Wrong local nonce/action'
                assert 0 <= time.time()-start.stat().st_mtime < 2, 'Stale local start request'
                clicked = True; break
            spin(.1)
        assert clicked, 'Local start timed out; no goal sent'
        guard(stationary=True); goal.stamp = node.get_clock().now().to_msg()
        def receive_feedback(msg):
            feedback.append(dict(at=time.monotonic(), data=message_to_ordereddict(msg.feedback)))
        # Retain the pending future for cleanup if guards fail before its response.
        pending_goal = client.send_goal_async(goal, feedback_callback=receive_feedback, goal_uuid=goal_uuid)
        goal_sent = True
        handle = wait(pending_goal)
        assert handle.accepted, 'Goal rejected; no retry'
        event('accepted', operation=args.operation, action_id=args.action_id, goal_uuid=goal_uuid_values)
        write_gate('running', token, '观察顶升；异常立即按物理急停')
        result_future = handle.get_result_async(); began = time.monotonic()
        while not result_future.done() and time.monotonic()-began < 35:
            spin(.05); guard()
            samples.append(dict(at=time.monotonic(), states={k:v[1] for k,v in latest.items()}))
            if args.operation == 'cancel' and time.monotonic()-began >= .5:
                cancel_once()
        result = wait(result_future)
        expected = GoalStatus.STATUS_CANCELED if args.operation == 'cancel' else GoalStatus.STATUS_SUCCEEDED
        assert result.status == expected, f'Unexpected terminal status {result.status}'
        assert result.result.action_id == args.action_id and result.result.stopped_confirmed and result.result.holding_verified
        assert result.result.reason == 0 and result.result.outcome == (3 if args.operation == 'cancel' else 2)
        if args.operation != 'cancel':
            assert result.result.homed and result.result.position_valid
            assert abs(result.result.final_height_um-args.target_mm*1000) <= 500
        event('terminal', status=result.status, result=message_to_ordereddict(result.result))
        for _ in range(50):
            spin(.1); guard(); assert latest['mechanism'][1]['lift_state'] == 1
            samples.append(dict(at=time.monotonic(), states={k:v[1] for k,v in latest.items()}))
        write_gate('done', token, '动作及停车保持完成，等待实物确认')
    except Exception as exc:
        error = str(exc); event('aborted', error=error)
        try:
            cancel_once()
            if handle is not None and handle.accepted:
                if result_future is None: result_future = handle.get_result_async()
                cleanup_result = wait(result_future, seconds=8, check=False)
                event('cleanup_terminal', status=cleanup_result.status,
                      result=message_to_ordereddict(cleanup_result.result))
        except Exception as cleanup:
            event('cleanup_failed_use_estop', error=str(cleanup))
        write_gate('aborted', '', error)
    finally:
        Path(args.out).write_text(json.dumps(dict(events=events, feedback=feedback, samples=samples,
            error=error, cancel_sent=cancel_sent, goal_uuid=goal_uuid_values), ensure_ascii=False, indent=2)+'\n', encoding='utf-8')
        node.destroy_node(); rclpy.shutdown()
    if error: raise SystemExit(1)

if __name__ == '__main__': main()
