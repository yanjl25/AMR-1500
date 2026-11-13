#!/usr/bin/env python3
"""灯光台架：只发布light_cmd，采集system_status，不发布运动命令。
在匹配的Humble/amr_msgs环境运行。sequence执行命令实验，observe只采集。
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
import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from amr_msgs.msg import LightCommand, SystemStatus

NORMAL = [255, 0, 0, 0, 255, 0, 0, 0, 255, 255, 255, 255]
CHARGING = [255, 120, 0] * 4

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--mode', choices=['observe', 'sequence', 'hold', 'once'], default='observe')
    ap.add_argument('--duration', type=float, default=10)
    ap.add_argument('--seq-start', type=int, default=1)
    ap.add_argument('--ttl-ms', type=int, default=3000)
    ap.add_argument('--out', required=True)
    args = ap.parse_args()
    rclpy.init()
    node = rclpy.create_node('amr_light_bench_probe')
    qos = QoSProfile(depth=3, reliability=ReliabilityPolicy.BEST_EFFORT,
                     durability=DurabilityPolicy.VOLATILE)
    output = open(args.out, 'a', encoding='utf-8')
    latest = None
    seq = args.seq_start
    count = 0

    def record(kind, **data):
        row = dict(kind=kind, monotonic=time.monotonic(), **data)
        output.write(json.dumps(row, ensure_ascii=False, default=int) + '\n'); output.flush()

    def received(msg):
        nonlocal latest, count
        latest = msg; count += 1
        record('status', uptime_ms=msg.uptime_ms, online=msg.agent_online,
               valid=msg.light_state_valid, age_ms=msg.light_state_age_ms,
               send_ok=msg.light_last_send_ok, frames=msg.light_tx_frames,
               errors=msg.light_tx_errors, rgb=list(msg.light_target_rgb),
               mode=list(msg.light_mode), freq=list(msg.light_freq_hz),
               heap=msg.free_heap_bytes, min_heap=msg.min_free_heap_bytes,
               wd_bad=msg.watchdog_unhealthy_count)

    sub = node.create_subscription(SystemStatus, '/system_status', received, qos)
    pub = node.create_publisher(LightCommand, '/light_cmd', qos)

    def spin(seconds):
        until = time.monotonic() + seconds
        while time.monotonic() < until:
            rclpy.spin_once(node, timeout_sec=0.1)

    def send(rgb=NORMAL, modes=None, prio=0, ttl=3000, operation=0):
        nonlocal seq
        msg = LightCommand()
        msg.seq = seq; seq = (seq + 1) & 0xffffffff or 1
        msg.operation = operation; msg.valid_for_ms = ttl; msg.prio = prio
        msg.rgb = rgb; msg.mode = modes or [0]*4
        msg.freq_hz = [1 if x >= 2 else 0 for x in msg.mode]
        pub.publish(msg)
        record('command', seq=msg.seq, operation=operation, ttl=ttl, prio=prio,
               rgb=rgb, mode=list(msg.mode))

    def expect(name, rgb, modes, timeout=5):
        nonlocal latest
        latest = None
        until = time.monotonic() + timeout
        while time.monotonic() < until:
            rclpy.spin_once(node, timeout_sec=0.1)
            if latest and latest.light_state_valid and latest.light_last_send_ok and \
                    list(latest.light_target_rgb) == rgb and list(latest.light_mode) == modes:
                record('check', name=name, passed=True)
                print('PASS:', name, flush=True)
                return
        record('check', name=name, passed=False)
        raise RuntimeError(name + ': 未收到符合预期的新遥测；检查本地安全覆盖/命令/网络')

    try:
        discovery_deadline = time.monotonic() + 20
        while time.monotonic() < discovery_deadline:
            spin(0.2)
            if latest is not None and (args.mode == 'observe' or pub.get_subscription_count() > 0):
                break
        if latest is None:
            raise RuntimeError('未收到system_status')
        if args.mode != 'observe' and pub.get_subscription_count() == 0:
            raise RuntimeError('尚未发现light_cmd订阅者')
        if args.mode == 'observe':
            spin(args.duration)
            print('OBSERVE:', count, 'samples; last RGB=', list(latest.light_target_rgb),
                  'mode=', list(latest.light_mode), 'heap=', latest.free_heap_bytes,
                  'errors=', latest.light_tx_errors, flush=True)
        elif args.mode == 'hold':
            start = time.monotonic(); next_send = start
            while time.monotonic() - start < args.duration:
                if time.monotonic() >= next_send:
                    send(ttl=args.ttl_ms); next_send += 1
                rclpy.spin_once(node, timeout_sec=0.1)
            print('HOLD ended; next_seq=', seq, flush=True)
        elif args.mode == 'once':
            send(ttl=args.ttl_ms); expect('单次新序号普通场景', NORMAL, [0]*4)
        else:
            send(); expect('普通四灯位场景', NORMAL, [0]*4)
            start = time.monotonic(); next_send = start
            while time.monotonic() - start < 7:
                if time.monotonic() >= next_send:
                    send(); next_send += 1
                rclpy.spin_once(node, timeout_sec=0.1)
            expect('1Hz刷新超过两倍TTL仍保持', NORMAL, [0]*4, timeout=2)
            expect('停止刷新后TTL到期全灭', [0]*12, [1]*4, timeout=5)
            send(ttl=10000); expect('普通层恢复', NORMAL, [0]*4)
            send(CHARGING, [2]*4, prio=1, ttl=10000)
            expect('充电层覆盖普通层', CHARGING, [2]*4)
            send(ttl=10000)
            expect('仅更新普通层不会释放充电层', CHARGING, [2]*4, timeout=2)
            send(prio=1, operation=1, ttl=0)
            expect('CLEAR充电层回退普通层', NORMAL, [0]*4)
            send(operation=1, ttl=0)
            expect('CLEAR普通层后全灭', [0]*12, [1]*4)
            print('SEQUENCE PASS; next_seq=', seq, flush=True)
        record('finished', samples=count, next_seq=seq)
    finally:
        output.close(); node.destroy_node(); rclpy.shutdown()

if __name__ == '__main__':
    main()
