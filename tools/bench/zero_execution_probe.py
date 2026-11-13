#!/usr/bin/env python3
"""Humble静止命令验证：一次STOP或VELOCITY零速，TTL200ms。

仅在已明确授权人工重启、并完成新固件只读预检后运行。不清安全锁存。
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
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--command', choices=('velocity', 'stop'), default='velocity',
                        help='velocity保持使能零速；stop为mode=0/enable=false')
    parser.add_argument('--seq', type=int, default=1,
                        help='序号；发送前两项历史序号必须均为seq-1')
    parser.add_argument('--udp-log', type=Path,
                        help='追加中的UDP日志；发送1秒后截取新NOCMD/目标0证据')
    args = parser.parse_args()
    if not 1 <= args.seq <= 0xffffffff:
        parser.error('seq必须为1..UINT32_MAX，本脚本不做序号回绕测试')
    if args.udp_log is not None and not args.udp_log.is_file():
        parser.error('udp-log必须为已存在且正在追加的日志')
    args.out.parent.mkdir(parents=True, exist_ok=True)
    with args.out.open('x', encoding='utf-8', buffering=1) as output:
        rclpy.init()
        node = rclpy.create_node('amr_zero_execution_probe')
        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT,
                         durability=DurabilityPolicy.VOLATILE)
        latest, arrivals, counts = {}, {}, {}
        baseline = None
        def record(kind, **fields):
            output.write(json.dumps(dict(kind=kind, monotonic=time.monotonic(), **fields),
                                    ensure_ascii=False, default=int) + '\n')
        def received(kind, msg):
            fields = {k: getattr(msg, k) for k in msg.get_fields_and_field_types()}
            fields = {k: list(v) if hasattr(v, '__len__') and not isinstance(v, str)
                      else v for k, v in fields.items()}
            latest[kind] = fields
            arrivals[kind] = time.monotonic()
            counts[kind] = counts.get(kind, 0) + 1
            record(kind, **fields)
        subscriptions = [node.create_subscription(cls, '/' + topic,
                lambda msg, kind=kind: received(kind, msg), qos)
            for kind, topic, cls in [('drive', 'system_status', SystemStatus),
                 ('safety', 'safety_state', SafetyState),
                 ('mechanism', 'mechanism_state', MechanismState),
                 ('system', 'system_status', SystemStatus)]]
        pub = node.create_publisher(MotionCommand, '/motion_cmd', qos)

        def guard():
            now = time.monotonic()
            for kind, ttl in [('drive', .3), ('safety', .3), ('mechanism', .5), ('system', 2.5)]:
                if now - arrivals.get(kind, 0) >= ttl:
                    raise RuntimeError(f'{kind}反馈缺失或过期')
            d, s, m, h = (latest[k] for k in ['drive', 'safety', 'mechanism', 'system'])
            if not (s['data_valid'] and not s['di_bits'] & 0x80 and
                    s['safety_latches'] == 0 and not s['blocked_directions'] & 0x0f):
                raise RuntimeError('安全状态未放行底盘，或急停仍按下/锁存')
            if not (d['velocity_valid'] and d['command_tracking_valid'] and
                    d['last_rx_seq'] in (args.seq-1, args.seq) and
                    d['last_exec_seq'] in (args.seq-1, args.seq) and
                    all(d[k] == 0 for k in ['left_mm_s', 'right_mm_s',
                        'feedback_linear_mm_s', 'feedback_angular_mrad_s'])):
                raise RuntimeError('速度无效/非零或命令序号异常')
            if not (m['lift_status_valid'] and m['rotate_status_valid'] and
                    m['lift_state'] == m['rotate_state'] == 1):
                raise RuntimeError('机构反馈无效或并非静止')
            if not (h['agent_online'] and h['health_valid'] and h['watchdog_unhealthy_count'] == 0):
                raise RuntimeError('系统或Agent状态异常')
            if baseline is not None:
                if h['light_tx_errors'] != baseline['light_errors']:
                    raise RuntimeError('灯带累计错误变化')
                if h['rejected_commands'] != baseline['rejected'] or h['accepted_commands'] not in (
                        baseline['accepted'], baseline['accepted'] + 1):
                    raise RuntimeError('命令计数异常')
            if node.count_publishers('/motion_cmd') != 1:
                raise RuntimeError('存在其他运动命令发布者或图发现未完成')

        def spin(seconds, checked=True):
            deadline = time.monotonic() + seconds
            while time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=.02)
                if checked:
                    guard()
        try:
            deadline = time.monotonic() + 20
            while time.monotonic() < deadline:
                spin(.1, checked=False)
                if len(latest) == 4 and pub.get_subscription_count() and node.count_publishers('/motion_cmd') == 1:
                    break
            guard()
            if (latest['drive']['last_rx_seq'] != args.seq-1 or
                    latest['drive']['last_exec_seq'] != args.seq-1):
                raise RuntimeError('发送前接收及执行历史必须均为seq-1')
            h = latest['system']
            baseline = dict(accepted=h['accepted_commands'], rejected=h['rejected_commands'],
                            light_errors=h['light_tx_errors'])
            record('baseline', **baseline)
            spin(2)  # Require fresh stationary feedback over a stable window.
            guard()
            if (latest['drive']['last_rx_seq'] != args.seq-1 or latest['drive']['last_exec_seq'] != args.seq-1 or
                    latest['system']['accepted_commands'] != baseline['accepted']):
                raise RuntimeError('静止预检期间出现新的命令，停止发送')
            msg = MotionCommand()
            msg.seq = args.seq
            msg.stamp.sec, msg.stamp.nanosec = divmod(node.get_clock().now().nanoseconds, 1000000000)
            msg.valid_for_ms = 200
            msg.linear_mm_s = msg.angular_mrad_s = 0
            msg.mode = 0 if args.command == 'stop' else 1
            msg.enable = args.command != 'stop'
            record('sent', seq=msg.seq, mode=msg.mode, enable=msg.enable, linear_mm_s=0, angular_mrad_s=0,
                   valid_for_ms=200, stamp_sec=msg.stamp.sec, stamp_nanosec=msg.stamp.nanosec)
            pub.publish(msg)
            sent_at = time.monotonic()
            print(f'SENT: single {args.command} zero command, seq={args.seq}, TTL=200ms', flush=True)
            deadline = sent_at + 4
            while time.monotonic() < deadline:
                spin(.02)
                d, h = latest['drive'], latest['system']
                if d['last_rx_seq'] == d['last_exec_seq'] == args.seq and h['accepted_commands'] == baseline['accepted'] + 1:
                    record('verified_execution', rx=args.seq, exec=args.seq, delay_s=time.monotonic()-sent_at)
                    break
            else:
                raise RuntimeError('未观察到双侧零速提交成功及对应执行序号')
            # Start after TTL plus a generous margin; earlier log lines cannot
            # prove the post-expiry path. This is not a parking latency measure.
            spin(max(0, sent_at + 1 - time.monotonic()))
            udp_offset = args.udp_log.stat().st_size if args.udp_log else None
            spin(3)  # No refresh; observe well beyond TTL.
            if latest['drive']['last_rx_seq'] != args.seq or latest['drive']['last_exec_seq'] != args.seq:
                raise RuntimeError('无重连时历史序号未保持')
            if latest['system']['accepted_commands'] != baseline['accepted'] + 1:
                raise RuntimeError('接受计数不符合单次发送')
            if args.udp_log is not None:
                with args.udp_log.open('rb') as source:
                    source.seek(udp_offset)
                    new_lines = source.read().decode('utf-8', errors='replace').splitlines()
                evidence = [line for line in new_lines if '[motor]' in line and
                            '| NOCMD ' in line and 'cmd=0,0' in line]
                if not evidence:
                    raise RuntimeError('TTL后未获得新鲜UDP NOCMD/目标0证据；不能判为过期停车通过')
                record('verified_expiry_path', lines=evidence,
                       note='联合日志验证进入NOCMD，不测物理停车时延')
            record('finished', counts=counts, latest=latest, seconds_since_send=time.monotonic()-sent_at)
            print(f'PASS: rx=exec={args.seq}, all speeds remain zero, no refresh', flush=True)
        except Exception as error:
            record('failed', error=str(error), latest=latest)
            raise
        finally:
            node.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    main()
