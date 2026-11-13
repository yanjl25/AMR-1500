#!/usr/bin/env python3
"""架空Agent掉线的短脉冲发布端。只准备掉线证据，不单独判停车通过。

50mm/s、20Hz、TTL100ms、最多1秒/20条；由本地开始门启动。
取得近期实际双轮转动证据后写drop.json，退出发布者；外部控制器终止Agent。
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
from pathlib import Path
from raised_estop_probe import start_requested, motion_evidence
from raised_wheel_probe import guard


def controller_ready(path, now=None):
    # DrvFS can briefly expose no file while the WSL host replaces its heartbeat.
    # Retry only this transient read, then fail closed; never extend the 2s lease.
    for attempt in range(3):
        try:
            controller = json.loads(path.read_text(encoding='utf-8'))
            age = (time.monotonic() if now is None else now)-controller['monotonic']
            return controller.get('state') == 'armed' and 0 <= age <= 2
        except FileNotFoundError:
            if attempt == 2:
                return False
            time.sleep(.005)
    return False


def write_drop_request(path, event):
    # ROS fixed-size uint8 arrays contain NumPy scalars after list conversion.
    # Match the full JSONL recorder's conversion for this second JSON sink.
    temporary = path.with_suffix('.tmp')
    temporary.write_text(json.dumps(event,ensure_ascii=False,default=int),encoding='utf-8')
    temporary.replace(path)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('out', 'ready-file', 'start-file', 'drop-file', 'controller-file'):
        parser.add_argument('--'+name, type=Path, required=True)
    args = parser.parse_args()
    paths = [args.out, args.ready_file, args.start_file, args.drop_file]
    if len(set(p.resolve() for p in paths)) != 4 or any(p.exists() for p in paths):
        parser.error('必须使用四个不同且不存在的本轮文件')
    import rclpy
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
    from amr_msgs.msg import MotionCommand, SystemStatus, SafetyState, MechanismState
    args.out.parent.mkdir(parents=True, exist_ok=True)
    with args.out.open('x', encoding='utf-8', buffering=1) as output:
        rclpy.init()
        node = rclpy.create_node('amr_raised_agent_drop_probe')
        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT,
                         durability=DurabilityPolicy.VOLATILE)
        latest, arrivals, rows = {}, {}, []
        baseline = None
        seq = 0
        started = None
        handed_off = False
        token = secrets.token_hex(16)

        def record(kind, **fields):
            row = dict(kind=kind, monotonic=time.monotonic(), **fields)
            output.write(json.dumps(row, ensure_ascii=False, default=int)+'\n')
            return row

        def status(state, detail):
            tmp = args.ready_file.with_suffix('.tmp')
            tmp.write_text(json.dumps(dict(token=token, state=state, detail=detail), ensure_ascii=False), encoding='utf-8')
            tmp.replace(args.ready_file)

        def receive(kind, msg):
            fields = {k:getattr(msg,k) for k in msg.get_fields_and_field_types()}
            fields = {k:list(v) if hasattr(v,'__len__') and not isinstance(v,str) else v for k,v in fields.items()}
            latest[kind] = fields
            arrivals[kind] = time.monotonic()
            row = record(kind, **fields)
            if kind == 'drive':
                rows.append(row)

        subscriptions = [node.create_subscription(cls, '/'+topic,
            lambda msg,kind=kind:receive(kind,msg), qos) for kind,topic,cls in
            (('drive','system_status',SystemStatus), ('safety','safety_state',SafetyState),
             ('mechanism','mechanism_state',MechanismState), ('system','system_status',SystemStatus))]
        pub = node.create_publisher(MotionCommand, '/motion_cmd', qos)

        def check():
            if not controller_ready(args.controller_file):
                raise RuntimeError('掉线控制器未就绪或心跳过期')
            guard(latest, arrivals, time.monotonic(), baseline, seq)
            if node.count_publishers('/motion_cmd') != 1 or not pub.get_subscription_count():
                raise RuntimeError('发布者不唯一或STM32订阅丢失')

        def spin(seconds):
            deadline = time.monotonic()+seconds
            while time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=.01)
                check()

        def send(stop=False):
            nonlocal seq
            seq += 1
            msg = MotionCommand()
            msg.seq = seq
            msg.stamp.sec,msg.stamp.nanosec = divmod(node.get_clock().now().nanoseconds,1000000000)
            msg.valid_for_ms = 200 if stop else 100
            msg.linear_mm_s = 0 if stop else 50
            msg.angular_mrad_s = 0
            msg.mode = 0 if stop else 1
            msg.enable = not stop
            record('sent', seq=seq, mode=msg.mode, speed=msg.linear_mm_s, ttl_ms=msg.valid_for_ms)
            pub.publish(msg)

        try:
            deadline = time.monotonic()+20
            while time.monotonic() < deadline:
                rclpy.spin_once(node,timeout_sec=.1)
                if len(latest)==4 and pub.get_subscription_count() and node.count_publishers('/motion_cmd')==1:
                    break
            check()
            baseline = dict(latest['system'])
            if baseline['accepted_commands'] != 0 or baseline['rejected_commands'] != 0:
                raise RuntimeError('需要人工重启后的空命令基线')
            spin(2)
            if any(r[k]!=0 for r in rows for k in ('left_mm_s','right_mm_s')):
                raise RuntimeError('预检未连续静止')
            record('baseline', **baseline)
            status('ready','掉线测试就绪：点击后5秒倒计时，仅1秒短脉冲')
            print('READY: waiting for local start; no motion yet',flush=True)
            deadline = time.monotonic()+120
            heartbeat = 0
            while time.monotonic() < deadline:
                spin(.1)
                if start_requested(args.start_file,token):
                    break
                if time.monotonic()-heartbeat >= .5:
                    status('ready','掉线测试就绪，尚未开始运动')
                    heartbeat = time.monotonic()
            else:
                raise RuntimeError('等待开始超时，未启动运动')
            check()
            record('local_start_accepted')
            started = time.monotonic()
            status('moving','短脉冲运行；随后自动终止Agent，异常请按物理急停')
            while seq < 20 and time.monotonic() < started+1:
                due = started+seq*.05
                spin(max(0,due-time.monotonic()))
                check()
                if time.monotonic() >= started+1:
                    break
                if time.monotonic()-due > .05:
                    raise RuntimeError('调度落后，不继续刷新')
                send()
            count = motion_evidence(rows,started,time.monotonic())
            # Flush evidence before requesting drop. No command is sent afterwards.
            event = record('drop_requested',last_seq=seq,moving_samples=count,latest=latest,
                           limitation='TTL兜底保留，不能独立归因停车原因')
            write_drop_request(args.drop_file,event)
            handed_off = True
            status('offline','非零刷新已结束；等待独立UDP观察和只读重连核对')
            print('DROP REQUESTED: publisher exits; no software STOP sent',flush=True)
        except Exception as error:
            record('failed',error=str(error),latest=latest)
            status('failed',str(error))
            raise
        finally:
            if started is not None and not handed_off:
                try:
                    send(stop=True)
                    rclpy.spin_once(node,timeout_sec=.05)
                except Exception as error:
                    record('cleanup_stop_failed',error=str(error))
            node.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    main()
