#!/usr/bin/env python3
"""Humble板级命令入口测试：只发送STOP零速，必须持续按住硬件急停。

sequence检查接收/重放/时间戳/TTL及到期历史；reconnect检查新Agent会话从1开始。
不发布机构、灯光或安全清除命令，不请求驱动器使能。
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
import time
from pathlib import Path

import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from amr_msgs.msg import MotionCommand, SystemStatus, SafetyState, MechanismState


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--mode', choices=['sequence', 'reconnect'], required=True)
    parser.add_argument('--out', type=Path, required=True)
    args = parser.parse_args()
    args.out.parent.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    node = rclpy.create_node('amr_command_guard_probe')
    qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT,
                     durability=DurabilityPolicy.VOLATILE)
    latest, received_at, counts = {}, {}, {}
    output = args.out.open('x', encoding='utf-8', buffering=1)
    def record(kind, **fields):
        output.write(json.dumps(dict(kind=kind, monotonic=time.monotonic(), **fields),
                                ensure_ascii=False, default=int) + '\n')
    def received(kind, msg):
        fields = {key: getattr(msg, key) for key in msg.get_fields_and_field_types()}
        fields = {key: list(value) if hasattr(value, '__len__') and not isinstance(value, str)
                  else value for key, value in fields.items()}
        latest[kind] = fields
        received_at[kind] = time.monotonic()
        counts[kind] = counts.get(kind, 0) + 1
        record(kind, **fields)
    subs = [node.create_subscription(cls, '/' + topic,
                lambda msg, kind=kind: received(kind, msg), qos)
            for kind, topic, cls in [('drive', 'system_status', SystemStatus),
                 ('safety', 'safety_state', SafetyState),
                 ('mechanism', 'mechanism_state', MechanismState),
                 ('system', 'system_status', SystemStatus)]]
    pub = node.create_publisher(MotionCommand, '/motion_cmd', qos)
    initial_errors = None

    def guard():
        now = time.monotonic()
        for kind, ttl in [('drive', .3), ('safety', .3), ('mechanism', .5), ('system', 2.5)]:
            if now - received_at.get(kind, 0) >= ttl:
                raise RuntimeError(f'{kind}状态缺失或过期，停止发送')
        d, s, m, h = (latest[k] for k in ['drive', 'safety', 'mechanism', 'system'])
        if not (s['data_valid'] and s['di_bits'] & 0x80 and
                s['safety_latches'] & 1 and s['blocked_directions'] == 255):
            raise RuntimeError('必须持续按住急停且锁存和全方向禁止生效')
        if not (d['velocity_valid'] and d['command_tracking_valid'] and
                d['last_exec_seq'] == 0 and all(d[k] == 0 for k in
                ['left_mm_s', 'right_mm_s', 'feedback_linear_mm_s', 'feedback_angular_mrad_s'])):
            raise RuntimeError('底盘反馈无效、非零速度或执行序号异常')
        if not (m['lift_status_valid'] and m['rotate_status_valid'] and
                m['lift_state'] == m['rotate_state'] == 1):
            raise RuntimeError('机构状态无效或并非静止')
        if not (h['agent_online'] and h['health_valid'] and h['watchdog_unhealthy_count'] == 0):
            raise RuntimeError('Agent或系统健康状态异常')
        if initial_errors is not None and h['light_tx_errors'] != initial_errors:
            raise RuntimeError('灯带错误数变化，停止测试')
        if node.count_publishers('/motion_cmd') != 1:
            raise RuntimeError('发现其他运动命令发布者或图发现未完成')

    def spin(seconds, checked=True):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.02)
            if checked:
                guard()

    def await_result(rx, accepted, rejected):
        deadline = time.monotonic() + 4
        while time.monotonic() < deadline:
            spin(.02)
            h, d = latest['system'], latest['drive']
            if (h['accepted_commands'] == accepted and h['rejected_commands'] == rejected
                    and d['last_rx_seq'] == rx):
                spin(.2)  # Include several control cycles after reception.
                guard()
                record('verified', rx=rx, exec=latest['drive']['last_exec_seq'],
                       accepted=latest['system']['accepted_commands'],
                       rejected=latest['system']['rejected_commands'])
                print('VERIFIED', rx, accepted, rejected, flush=True)
                return
        raise RuntimeError(f'未达到预期 rx={rx}, accepted={accepted}, rejected={rejected}')

    def send(seq, label, offset_ns=0, ttl=200, mode=0):
        guard()
        msg = MotionCommand()
        msg.seq = seq
        stamp = node.get_clock().now().nanoseconds + offset_ns
        msg.stamp.sec, msg.stamp.nanosec = divmod(stamp, 1000000000)
        msg.valid_for_ms = ttl
        msg.linear_mm_s = msg.angular_mrad_s = 0
        msg.mode = mode
        msg.enable = False
        record('sent', label=label, seq=seq, stamp_sec=msg.stamp.sec,
               stamp_nanosec=msg.stamp.nanosec, ttl=ttl, mode=mode, enable=False,
               linear_mm_s=0, angular_mrad_s=0)
        pub.publish(msg)
        print('SENT', label, seq, flush=True)

    try:
        deadline = time.monotonic() + 20
        while time.monotonic() < deadline:
            spin(.1, checked=False)
            if len(latest) == 4 and pub.get_subscription_count() and node.count_publishers('/motion_cmd') == 1:
                break
        guard()
        initial_errors = latest['system']['light_tx_errors']
        if latest['drive']['last_rx_seq'] != 0:
            raise RuntimeError('当前会话接收序号不是0；需要先只重连Agent，不能清安全锁存')
        accepted = latest['system']['accepted_commands']
        rejected = latest['system']['rejected_commands']
        record('baseline', accepted=accepted, rejected=rejected, light_errors=initial_errors)
        spin(1)
        send(1, 'valid_zero_stop')
        accepted += 1
        await_result(1, accepted, rejected)
        if args.mode == 'sequence':
            for label, seq, offset, ttl, mode in [
                ('duplicate', 1, 0, 200, 0),
                ('expired', 2, -1000000000, 200, 0),
                ('future_stamp', 2, 1000000000, 200, 0),
                ('zero_seq', 0, 0, 200, 0),
                ('excess_ttl', 2, 0, 201, 0),
                ('unknown_mode', 2, 0, 200, 255)]:
                send(seq, label, offset, ttl, mode)
                rejected += 1
                await_result(1, accepted, rejected)
            send(2, 'next_valid_zero_stop')
            accepted += 1
            await_result(2, accepted, rejected)
        spin(1)  # TTL elapsed, historical sequence remains, execution still 0.
        record('finished', mode=args.mode, counts=counts, latest=latest)
        print('PASS', args.mode, flush=True)
    except Exception as error:
        record('failed', error=str(error), latest=latest)
        raise
    finally:
        output.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
