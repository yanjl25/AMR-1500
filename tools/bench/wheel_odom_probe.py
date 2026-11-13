"""Readonly standard wheel odometry acceptance; never sends control commands.

Run with matching Humble/amr_msgs 0.2.0. Records standard messages and status.
Checks only a stationary held-ESTOP session, not ground travel accuracy.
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
import math
import time
from pathlib import Path

import rclpy
from rclpy.qos import qos_profile_sensor_data
from rosidl_runtime_py.convert import message_to_ordereddict
from nav_msgs.msg import Odometry
from amr_msgs.msg import SystemStatus, SafetyState


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out', required=True)
    parser.add_argument('--duration', type=float, default=60.)
    args = parser.parse_args()
    assert args.duration >= 10
    rclpy.init()
    node = rclpy.create_node('wheel_odom_readonly_probe')
    latest = {}
    samples = []
    stamps = []
    received_at = []
    failure = None
    subscriptions = []

    def receive(name):
        def callback(msg):
            latest[name] = (time.monotonic(), msg)
            if name == 'odom':
                samples.append(message_to_ordereddict(msg))
                received_at.append(time.monotonic())
        return callback

    for name, topic, kind in [('odom', '/wheel/odom', Odometry),
                               ('system', '/system_status', SystemStatus),
                               ('safety', '/safety_state', SafetyState)]:
        subscriptions.append(node.create_subscription(kind, topic, receive(name), qos_profile_sensor_data))
    try:
        warmup = time.monotonic()+15
        while len(latest) != 3 and time.monotonic() < warmup:
            rclpy.spin_once(node, timeout_sec=.1)
        assert len(latest) == 3, 'Missing odometry/system/safety topic'
        deadline = time.monotonic()+args.duration
        last_count = 0
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.05)
            now = time.monotonic()
            assert all(0 <= now-t < .5 for t, _ in latest.values()), 'State/odometry stream stale'
            system = latest['system'][1]
            safety = latest['safety'][1]
            assert safety.data_valid and safety.di_bits & 0x80 and safety.safety_latches & 1, 'Held ESTOP required'
            assert system.agent_online and system.health_valid and not system.watchdog_unhealthy_count
            assert system.velocity_valid and system.odom_valid and system.odom_time_synced
            assert system.left_mm_s == system.right_mm_s == 0, 'Wheel feedback not stationary'
            if len(samples) == last_count:
                continue
            last_count = len(samples)
            odom = latest['odom'][1]
            assert odom.header.frame_id == 'odom' and odom.child_frame_id == 'base_link'
            stamp = odom.header.stamp.sec*1000000000+odom.header.stamp.nanosec
            assert not stamps or stamp > stamps[-1], 'Non-increasing measurement time'
            stamps.append(stamp)
            age = (node.get_clock().now().nanoseconds-stamp)/1e9
            assert -.05 <= age < .5, f'Measurement age {age:.3f}s'
            q = odom.pose.pose.orientation
            assert abs(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w-1) < 1e-5
            assert all(math.isfinite(x) for x in (odom.pose.pose.position.x,
                       odom.pose.pose.position.y, q.z, q.w))
            assert odom.twist.twist.linear.x == odom.twist.twist.angular.z == 0
            assert odom.pose.covariance[0] > 0 and odom.pose.covariance[35] > 0
        assert len(stamps) > args.duration*5, 'Too few new position pairs'
        print(f'PASS readonly Odometry: {len(samples)} samples; held ESTOP and stationary feedback')
    except BaseException as error:
        failure = repr(error)
        raise
    finally:
        Path(args.out).write_text(json.dumps(dict(failure=failure, received_at=received_at,
            samples=samples, latest={k:message_to_ordereddict(v[1]) for k,v in latest.items()}),
            ensure_ascii=False, indent=2)+'\n', encoding='utf-8')
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
