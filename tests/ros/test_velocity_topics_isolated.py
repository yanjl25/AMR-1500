"""Real Humble DDS/CDR check, isolated domain/network. Never connects an Agent."""
import json
import hashlib
import os
from pathlib import Path
import subprocess
import sys
import time
import xml.etree.ElementTree as ET
import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from rclpy.serialization import serialize_message, deserialize_message
from amr_msgs.msg import MechanismCommand, MechanismState, FirmwareDiagnostics, SystemStatus, SafetyState, BatteryState, LightCommand
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry

OUT = Path(os.environ.get('AMR_VELOCITY_TEST_OUT', '/project/build/velocity_topics_20261021/ros-isolated'))
OUT.mkdir(parents=True, exist_ok=True)
profile_path = Path(os.environ['FASTRTPS_DEFAULT_PROFILES_FILE'])
profile = ET.parse(profile_path)
ns = {'dds': 'http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles'}
assert profile.findtext('.//dds:useBuiltinTransports', namespaces=ns) == 'false'
assert profile.findtext('.//dds:transport_descriptor/dds:type', namespaces=ns) == 'UDPv4'
assert profile.findtext('.//dds:maxMessageSize', namespaces=ns) == '1200'
RECORD = OUT / f'monitor-{time.time_ns()}.jsonl'
qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.VOLATILE)
sizes = {}
for cls in [MechanismCommand, MechanismState, FirmwareDiagnostics, SystemStatus, SafetyState, BatteryState, LightCommand, Twist, Odometry]:
    msg = cls()
    if cls is MechanismState:
        assert not any(hasattr(msg, name) for name in ('sensor_bits', 'sensor_valid_bits', 'drive_status_valid_bits', 'lift_stamp', 'rotate_stamp', 'time_synced'))
        msg.lift_upper_active=True; msg.lift_lower_active=False; msg.rotate_zero_active=True
        msg.lift_upper_valid=True; msg.lift_lower_valid=False; msg.rotate_zero_valid=True
        msg.lift_drive_status_valid=False; msg.rotate_drive_status_valid=True
    if cls is SafetyState:
        assert not any(hasattr(msg, name) for name in ('di_bits', 'do_bits', 'safety_latches', 'blocked_directions'))
        msg.estop_pressed=False; msg.estop_latched=True; msg.low_battery_latched=True
        msg.output_out07_enabled=True; msg.chassis_forward_blocked=True; msg.lift_down_blocked=False
    if cls is MechanismCommand:
        msg.lift_velocity = .01
        msg.rotate_velocity = -1.25
    if cls is Odometry:
        msg.header.frame_id='odom'
        msg.child_frame_id='base_link'
    raw = serialize_message(msg)
    assert deserialize_message(raw, cls) == msg
    sizes[cls.__name__] = len(raw)
    assert len(raw) < 1024
try:
    from amr_msgs.msg import MotionCommand
    raise AssertionError('legacy MotionCommand still generated')
except ImportError:
    pass
try:
    from amr_msgs.action import Lift
    raise AssertionError('legacy Lift action still generated')
except ImportError:
    pass

rclpy.init()
node = rclpy.create_node('isolated_firmware_simulator')
pub_d = node.create_publisher(FirmwareDiagnostics, '/firmware_diagnostics', qos)
pub_m = node.create_publisher(MechanismState, '/mechanism_state', qos)
pub_s = node.create_publisher(SystemStatus, '/system_status', qos)
pub_b = node.create_publisher(BatteryState, '/battery_state', qos)
pub_safe = node.create_publisher(SafetyState, '/safety_state', qos)
pub_odom = node.create_publisher(Odometry, '/wheel/odom', qos)
commands = [('/cmd_vel', Twist), ('/mechanism_cmd', MechanismCommand), ('/light_cmd', LightCommand)]
received = {}
command_subs = []
command_pubs = []
for topic, cls in commands:
    def receive_command(msg, topic=topic):
        received[topic] = msg
    command_subs.append(node.create_subscription(cls, topic, receive_command, qos))
    command_pubs.append(node.create_publisher(cls, topic, qos))
reader = subprocess.Popen([sys.executable, '/project/tools/amr_debug_monitor.py', '--build-id', '123',
                           '--seconds', '15', '--out', str(RECORD)], stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                          text=True, env=os.environ.copy())
def subscriptions(topic):
    return [x for x in node.get_subscriptions_info_by_topic(topic) if x.node_name == 'amr_debug_readonly']

def wait_for(predicate, timeout=5):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=.05)
        if predicate():
            return
    raise AssertionError('DDS condition timed out')

try:
    wait_for(lambda: pub_d.get_subscription_count() == 1)
    assert not subscriptions('/mechanism_state') and not subscriptions('/system_status')
    d = FirmwareDiagnostics(interface_version=300, build_id=123, uptime_ms=1000)
    for _ in range(4):
        pub_d.publish(d)
        rclpy.spin_once(node, timeout_sec=.1)
    assert not subscriptions('/mechanism_state')
    d.interface_version = 401
    d.uptime_ms = 2000
    pub_d.publish(d)
    wait_for(lambda: bool(subscriptions('/mechanism_state')))
    wait_for(lambda: all(pub.get_subscription_count() for pub in [pub_m,pub_s,pub_b,pub_safe,pub_odom]))
    # Humble Fast DDS graph does not expose remote history/depth reliably
    # (reports depth=0). Verify discoverable policies, retain requested depth
    # separately; never treat graph metadata as proof of queue capacity.
    assert subscriptions('/mechanism_state')[0].qos_profile.reliability == ReliabilityPolicy.BEST_EFFORT
    wait_for(lambda: all(pub.get_subscription_count() for pub in command_pubs))
    twist = Twist()
    twist.linear.x = -.05
    twist.angular.z = .2
    command_pubs[0].publish(twist)
    command_pubs[1].publish(MechanismCommand(lift_velocity=.01, rotate_velocity=-.2))
    command_pubs[2].publish(LightCommand())
    wait_for(lambda: len(received) == 3)
    assert received['/cmd_vel'].linear.x == -.05
    assert received['/mechanism_cmd'].rotate_velocity == -.2
    assert all('amr_msgs/action/' not in kind for _, kinds in node.get_service_names_and_types() for kind in kinds)
    for topic, _ in commands:
        assert not any(info.node_name == 'amr_debug_readonly' for info in node.get_publishers_info_by_topic(topic))
    for i in range(6):
        pub_m.publish(MechanismState(uptime_ms=2000+i*20, lift_height=.01, lift_velocity=.005,
                                     lift_position_valid=True, lift_velocity_valid=True,
                                     rotate_angle=7.0, rotate_position_valid=True))
        pub_s.publish(SystemStatus(uptime_ms=2000+i*20, agent_online=True))
        pub_b.publish(BatteryState(uptime_ms=2000+i*20))
        pub_safe.publish(SafetyState(uptime_ms=2000+i*20, data_valid=True,
                                    estop_pressed=False, estop_latched=True, low_battery_latched=True,
                                    output_out07_enabled=True, chassis_forward_blocked=True))
        odometry=Odometry()
        odometry.header.frame_id='odom'
        odometry.child_frame_id='base_link'
        odometry.pose.pose.orientation.w=1.0
        pub_odom.publish(odometry)
        time.sleep(.05)
    d.uptime_ms = 3000
    pub_d.publish(d)
    # No new diagnostic: gate must unsubscribe even while state traffic exists.
    wait_for(lambda: not subscriptions('/mechanism_state'), timeout=4.5)
    d.uptime_ms = 4010
    pub_d.publish(d)
    wait_for(lambda: bool(subscriptions('/mechanism_state')))
    d.uptime_ms = 5000
    d.build_id = 124
    pub_d.publish(d)
    wait_for(lambda: not subscriptions('/mechanism_state'))
    d.uptime_ms = 6000
    d.build_id = 123
    pub_d.publish(d)
    wait_for(lambda: bool(subscriptions('/mechanism_state')))
    pub_m.publish(MechanismState(uptime_ms=6000))
    pub_s.publish(SystemStatus(uptime_ms=6000))
    stdout, _ = reader.communicate(timeout=18)
    print(stdout)
    assert reader.returncode == 0
    rows = [json.loads(x) for x in RECORD.read_text().splitlines()]
    assert rows[-1]['summary']['counts']['/mechanism_state'] >= 1
    safety_rows=[x['message'] for x in rows if x.get('topic')=='/safety_state']
    assert any(x['estop_latched'] and not x['estop_pressed'] and x['low_battery_latched']
               and x['output_out07_enabled'] and x['chassis_forward_blocked']
               and not x['lift_down_blocked'] for x in safety_rows)
    assert all(rows[-1]['summary']['counts'].get(topic,0) for topic in [
        '/firmware_diagnostics','/mechanism_state','/system_status','/safety_state','/battery_state','/wheel/odom'])
    missing_sdk = subprocess.run([sys.executable, '-S', '/project/tools/amr_debug_monitor.py', '--build-id', '123',
        '--out', str(OUT/'missing-sdk-must-not-be-created.jsonl')], capture_output=True, text=True)
    assert missing_sdk.returncode != 0 and '缺少配套ROS' in missing_sdk.stderr
    legacy_demo = subprocess.run([sys.executable, '/project/tools/amr_function_demo.py', '--execute',
        '--out', str(OUT/'legacy-demo-must-not-be-created.json')], capture_output=True, text=True, timeout=5)
    assert legacy_demo.returncode != 0 and '速度Topic' in legacy_demo.stderr
    assert not node.get_publishers_info_by_topic('/motion_cmd')
    result = {'status': 'passed', 'scope': 'isolated_DDS_no_hardware', 'serialized_bytes': sizes,
              'dds_profile': {'path': str(profile_path), 'sha256': hashlib.sha256(profile_path.read_bytes()).hexdigest(),
                              'builtin_transports': False, 'transport': 'UDPv4', 'max_message_bytes': 1200},
              'checks': ['CDR_roundtrip', 'legacy_types_absent', 'version_before_state_subscription',
                         'wrong_build_unsubscribes', 'stale_diagnostic_unsubscribes', 'best_effort_discovery',
                         'six_state_topics', 'three_formal_command_topics', 'monitor_has_no_publishers', 'missing_SDK_clear_failure',
                         'legacy_demo_rejected_before_publisher'],
              'qos_requested_depth': 1, 'remote_depth_verification': 'not_observable_in_Humble_FastDDS_graph',
              'record': str(RECORD)}
    (OUT / 'result.json').write_text(json.dumps(result, indent=2)+'\n')
    print(json.dumps(result))
finally:
    if reader.poll() is None:
        reader.terminate()
        reader.wait(timeout=5)
    node.destroy_node()
    rclpy.shutdown()
