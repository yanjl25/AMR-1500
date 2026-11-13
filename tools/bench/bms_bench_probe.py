#!/usr/bin/env python3
"""Humble 板级只读观察：不发布命令，保存 BatteryState/SystemStatus。"""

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
import time
from pathlib import Path

import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from amr_msgs.msg import BatteryState, SystemStatus


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--duration', type=float, default=120)
    parser.add_argument('--out', required=True)
    parser.add_argument('--all-states', action='store_true', help='同时记录底盘、安全与机构状态')
    args = parser.parse_args()
    path = Path(args.out)
    path.parent.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    node = rclpy.create_node('amr_bms_bench_observer')
    qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT,
                     durability=DurabilityPolicy.VOLATILE)
    counts = {'battery': 0, 'system': 0}
    if args.all_states:
        counts.update(drive=0, safety=0, mechanism=0)
    previous = None
    latest = {}
    with path.open('a', encoding='utf-8', buffering=1) as output:
        def record(kind, **fields):
            output.write(json.dumps(dict(kind=kind, monotonic=time.monotonic(), **fields),
                                    ensure_ascii=False, default=int) + '\n')

        def received(kind, message):
            nonlocal previous
            fields = {key: getattr(message, key) for key in message.get_fields_and_field_types()}
            # SystemStatus 中存在固定数组，转换为普通列表。
            fields = {key: list(value) if hasattr(value, '__len__') and not isinstance(value, str)
                      else value for key, value in fields.items()}
            counts[kind] += 1
            latest[kind] = fields
            record(kind, **fields)
            if kind == 'battery':
                state = (message.bms_online, message.data_valid, message.temperature_valid)
                if state != previous:
                    print('BATTERY:', fields, flush=True)
                    previous = state

        subscriptions = [
            node.create_subscription(BatteryState, '/battery_state',
                                     lambda msg: received('battery', msg), qos),
            node.create_subscription(SystemStatus, '/system_status',
                                     lambda msg: received('system', msg), qos),
        ]
        if args.all_states:
            from amr_msgs.msg import SystemStatus, SafetyState, MechanismState
            for kind, topic, message_type in (
                    ('drive', '/system_status', SystemStatus),
                    ('safety', '/safety_state', SafetyState),
                    ('mechanism', '/mechanism_state', MechanismState)):
                subscriptions.append(node.create_subscription(
                    message_type, topic, lambda msg, kind=kind: received(kind, msg), qos))
        try:
            deadline = time.monotonic() + 20
            while time.monotonic() < deadline and not all(counts.values()):
                rclpy.spin_once(node, timeout_sec=0.1)
            if not all(counts.values()):
                raise RuntimeError('未收到 BatteryState 与 SystemStatus，请检查 Agent/网络/消息版本')
            deadline = time.monotonic() + args.duration
            while time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.1)
            record('finished', counts=counts, latest=latest)
            print('FINISHED:', counts, 'last battery=', latest['battery'], flush=True)
        finally:
            for subscription in subscriptions:
                node.destroy_subscription(subscription)
            node.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    main()
