"""Real Humble transport simulator. Refuses every non-loopback network.
The automatic START here is simulator-only; the actual demo always asks locally.
"""
import json
import math
import os
from pathlib import Path
import subprocess
import sys
import threading
import time

assert os.environ.get('ROS_DOMAIN_ID') == '77'
assert os.environ.get('AMR_DEMO_SIMULATION') == '1'
assert set(os.listdir('/sys/class/net')) == {'lo'}, 'Requires docker --network none'
import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from amr_msgs.action import Lift, Rotate
from amr_msgs.msg import BatteryState, MechanismState, MotionCommand, SafetyState, SystemStatus
from nav_msgs.msg import Odometry

out = Path(sys.argv[1])
out.mkdir(exist_ok=False)
rclpy.init()
node = rclpy.create_node('isolated_six_step_simulator')
group = ReentrantCallbackGroup()
executor = MultiThreadedExecutor(num_threads=4)
executor.add_node(node)
mode = 'normal'
v = w = x = y = yaw = tray = height = 0.
rx = accepted = rejected = 0
last_command = last_tick = time.monotonic()
lift_active = rotate_active = False
goals = []
published = {key: node.create_publisher(kind, topic, qos_profile_sensor_data)
             for key, kind, topic in [('system', SystemStatus, '/system_status'),
                                      ('safety', SafetyState, '/safety_state'),
                                      ('mechanism', MechanismState, '/mechanism_state'),
                                      ('battery', BatteryState, '/battery_state'),
                                      ('odom', Odometry, '/wheel/odom')]}


def command(msg):
    global v, w, rx, accepted, rejected, last_command
    if mode == 'no_ack' or (mode == 'ack_stall' and accepted > 20):
        rejected += 1
        return
    v, w, rx = msg.linear_mm_s/1000, msg.angular_mrad_s/1000, msg.seq
    accepted += 1
    if mode == 'old_packet' and accepted % 30 == 0:
        # A previously accepted packet is replayed and rejected; the current
        # newer packet above remains accepted. No command lifetime refresh.
        rejected += 1
    last_command = time.monotonic()


subscription = node.create_subscription(MotionCommand, '/motion_cmd', command, qos_profile_sensor_data)


def tick():
    global x, y, yaw, last_tick, v, w
    now = time.monotonic()
    dt, last_tick = now-last_tick, now
    if now-last_command > .15:
        v = w = 0
    x += v*math.cos(yaw)*dt
    y += v*math.sin(yaw)*dt
    yaw += w*dt
    uptime = int(now*1000) % 2**32
    system = SystemStatus(uptime_ms=uptime, agent_online=True, health_valid=True,
                          velocity_valid=True, odom_valid=True, odom_time_synced=True,
                          odom_publishing=True, left_mm_s=round((v-w*.785/2)*1000),
                          right_mm_s=round((v+w*.785/2)*1000), last_rx_seq=rx,
                          last_exec_seq=(0 if mode == 'no_exec' else rx),
                          command_tracking_valid=True, accepted_commands=accepted,
                          rejected_commands=rejected)
    limit = 2 if height == 0 else 1 if height == 72 and mode != 'missing_limit' else 0
    mechanism = MechanismState(uptime_ms=uptime, lift_status_valid=True,
                               rotate_status_valid=True, lift_state=2 if lift_active else 1,
                               rotate_state=2 if rotate_active else 1, lift_homed=True,
                               lift_valid=True, rotate_homed=True, rotate_valid=True,
                               lift_position_mm=round(height), rotate_position_mrad=round(tray*math.pi/180),
                               limit_bits=limit, limit_valid_bits=3)
    odom = Odometry()
    odom.header.stamp = node.get_clock().now().to_msg()
    odom.header.frame_id, odom.child_frame_id = 'odom', 'base_link'
    odom.pose.pose.position.x, odom.pose.pose.position.y = x, y
    odom.pose.pose.orientation.z, odom.pose.pose.orientation.w = math.sin(yaw/2), math.cos(yaw/2)
    messages = dict(system=system, mechanism=mechanism, odom=odom,
                    safety=SafetyState(uptime_ms=uptime, data_valid=True, di_bits=4),
                    battery=BatteryState(uptime_ms=uptime, data_valid=True, bms_online=True, pack_ma=700))
    for key, msg in messages.items():
        if key == 'odom' and mode == 'stale_odom' and accepted > 20:
            continue
        published[key].publish(msg)


timer = node.create_timer(.02, tick, callback_group=group)


def accept_lift(request):
    goals.append(('lift', request.target_height_mm))
    return GoalResponse.REJECT if mode == 'reject_upper' and request.target_height_mm == 72 else GoalResponse.ACCEPT


def accept_rotate(request):
    goals.append(('rotate', request.target_angle_mdeg))
    return GoalResponse.ACCEPT


def execute(handle, axis):
    global height, tray, lift_active, rotate_active
    cls = Lift if axis == 'lift' else Rotate
    if axis == 'lift': lift_active = True
    else: rotate_active = True
    for _ in range(5):
        feedback = cls.Feedback(action_id=handle.request.action_id, homed=True, position_valid=True)
        handle.publish_feedback(feedback)
        time.sleep(.05)
    if axis == 'lift':
        height = handle.request.target_height_mm
        lift_active = False
    else:
        tray += (handle.request.target_angle_mdeg-tray) % 360000
        rotate_active = False
    result = cls.Result(action_id=handle.request.action_id, outcome=2, homed=True,
                        position_valid=True, stopped_confirmed=True, holding_verified=True)
    if axis == 'lift': result.final_height_um = round(height*1000)
    else: result.final_angle_mdeg = round(tray % 360000)
    handle.succeed()
    return result


servers = [ActionServer(node, Lift, '/lift', execute_callback=lambda h: execute(h, 'lift'),
                        goal_callback=accept_lift, cancel_callback=lambda _: CancelResponse.ACCEPT,
                        callback_group=group),
           ActionServer(node, Rotate, '/rotate', execute_callback=lambda h: execute(h, 'rotate'),
                        goal_callback=accept_rotate, cancel_callback=lambda _: CancelResponse.ACCEPT,
                        callback_group=group)]
thread = threading.Thread(target=executor.spin, daemon=True)
thread.start()
process = None
reports = []
scenarios = os.environ.get('AMR_DEMO_SIM_SCENARIOS', 'normal,reject_upper,missing_limit,stale_odom').split(',')
assert scenarios and set(scenarios) <= {'normal', 'reject_upper', 'missing_limit', 'stale_odom',
                                      'old_packet', 'no_ack', 'ack_stall', 'no_exec'}
try:
    for scenario in scenarios:
        mode = scenario
        v = w = x = y = yaw = tray = height = 0.
        rx = accepted = rejected = 0
        goals.clear()
        folder = out/scenario
        folder.mkdir()
        args = [sys.executable, '/amr/firmware/tools/amr_function_demo.py', '--execute',
                '--distance-m', '.1', '--out', str(folder/'result.json')]
        with (folder/'client.log').open('w') as log:
            process = subprocess.Popen(args, stdin=subprocess.PIPE, stdout=log, stderr=subprocess.STDOUT, text=True)
            delay = float(os.environ.get('AMR_DEMO_SIM_START_DELAY', '0'))
            assert 0 <= delay <= 15
            if delay:
                deadline = time.monotonic() + 25
                while '准备就绪后输入 START' not in (folder/'client.log').read_text() and time.monotonic() < deadline:
                    assert process.poll() is None
                    time.sleep(.05)
                time.sleep(delay)
            process.communicate(input='START\n', timeout=85)
        result = json.loads((folder/'result.json').read_text())
        if scenario in ('normal', 'old_packet'):
            assert process.returncode == 0, (folder/'client.log').read_text()
            assert goals == [('lift', 72), ('rotate', 120000), ('rotate', 240000), ('rotate', 0), ('lift', 0)], goals
            assert result['events'][-1]['event'] == 'demo_completed'
            if scenario == 'old_packet':
                assert any(e['event'] == 'command_rejection_observed' for e in result['events'])
        else:
            assert process.returncode != 0
            assert not any(axis == 'rotate' for axis, _ in goals), goals
            assert any(e['event'] == 'cleanup' for e in result['events'])
            assert not next(e for e in result['events'] if e['event'] == 'cleanup')['physical_estop_required']
            assert not any(e['event'] == 'demo_completed' for e in result['events'])
            if scenario == 'stale_odom': assert not goals
            if scenario in ('no_ack', 'ack_stall', 'no_exec'):
                assert not goals
                assert '回执' in next(e for e in result['events'] if e['event']=='demo_aborted')['reason']
        reports.append(dict(scenario=scenario, passed=True, goals=list(goals)))
        print(json.dumps(reports[-1]), flush=True)
finally:
    if process is not None and process.poll() is None:
        process.terminate()
        process.wait(timeout=5)
    (out/'summary.json').write_text(json.dumps(reports, indent=2))
    executor.shutdown(timeout_sec=5)
    thread.join(timeout=5)
    for server in servers: server.destroy()
    node.destroy_node()
    rclpy.shutdown()
assert len(reports) == len(scenarios)
