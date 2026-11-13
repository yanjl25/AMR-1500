#!/usr/bin/env python3
"""架空轮低速直线、转向及圆弧，默认最多1秒；3秒观察必须用STOP。

只允许车轮已架空、现场可操作急停、已人工重启且只读预检通过时运行。
没有机构命令。异常停止刷新，并尽力发一次STOP；不能替代硬件急停。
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

SPEED = 50
PULSE_SECONDS = 1.0
PERIOD = 0.05
MAX_FRAMES = 20
TTL_MS = 100
CASES = {
    'forward': (50, 0, (1, 1)),
    'reverse': (-50, 0, (-1, -1)),
    'ccw': (0, 100, (-1, 1)),
    'cw': (0, -100, (1, -1)),
    'arc_ccw': (50, 50, (1, 1)),
    'arc_cw': (50, -50, (1, 1)),
}


def case_guard(latest, arrivals, now, baseline, sent, base_seq, case, stopping=False):
    linear, angular, signs = CASES[case]
    guard(latest, arrivals, now, baseline, sent, base_seq, stopping,
          expected_signs=signs, angular_limit=200 if angular and not linear else 100)
    if stopping:
        return
    d = latest['drive']
    if linear and angular:
        if d['feedback_linear_mm_s'] < -5 or (1 if angular > 0 else -1)*d['feedback_angular_mrad_s'] < -10:
            raise RuntimeError('圆弧前进线速度或角速度反馈反向')
    elif angular:
        if abs(d['feedback_linear_mm_s']) > 20 or (1 if angular > 0 else -1)*d['feedback_angular_mrad_s'] < -10:
            raise RuntimeError('原地转向出现线速度偏移或角速度反向')
    elif (1 if linear > 0 else -1)*d['feedback_linear_mm_s'] < -5:
        raise RuntimeError('车体线速度反馈与测试方向相反')


def reached_direction(row, case):
    linear, angular, signs = CASES[case]
    if not row['velocity_valid'] or not all(20 <= sign*row[k] <= 80 for sign,k in
            zip(signs,('left_mm_s','right_mm_s'))):
        return False
    if linear and angular:
        return 20 <= row['feedback_linear_mm_s'] <= 80 and 20 <= (1 if angular > 0 else -1)*row['feedback_angular_mrad_s'] <= 80
    if angular:
        return abs(row['feedback_linear_mm_s']) <= 20 and 50 <= (1 if angular > 0 else -1)*row['feedback_angular_mrad_s'] <= 150
    return 20 <= (1 if linear > 0 else -1)*row['feedback_linear_mm_s'] <= 80 and abs(row['feedback_angular_mrad_s']) <= 100


class StopSettle:
    """Lab-only STOP acknowledgement and bounded settling, never a control input.

    TTL-only tests keep the original strict guard; no timed guess about expiry.
    """
    def __init__(self, seq, sent_at, expected_signs=(1, 1)):
        self.seq = seq
        self.sent_at = sent_at
        self.ack_at = None
        self.negative_at = None
        self.worst_left = 0
        self.worst_right = 0
        self.expected_signs = expected_signs

    def observe(self, drive, arrival, now):
        if self.ack_at is None:
            if drive['last_rx_seq'] != self.seq:
                if now - self.sent_at >= .3:
                    raise RuntimeError('300ms内未观察到STOP接收回执')
                return False
            self.ack_at = now
        elif drive['last_rx_seq'] != self.seq:
            raise RuntimeError('STOP回执后会话重置或出现其他命令')
        projected = [drive[k]*sign for k,sign in zip(('left_mm_s','right_mm_s'),self.expected_signs)]
        self.worst_left = min(self.worst_left, projected[0])
        self.worst_right = min(self.worst_right, projected[1])
        if min(projected) < -20:
            raise RuntimeError('STOP后反向轮速超过20mm/s实验边界')
        if min(projected) < -2:
            if self.negative_at is None:
                self.negative_at = arrival
            if now - self.negative_at >= .1:
                raise RuntimeError('STOP后负轮速连续保持达到100ms')
        else:
            self.negative_at = None
        if now - self.ack_at >= .3 and any(abs(drive[k]) > 2 for k in ('left_mm_s', 'right_mm_s')):
            raise RuntimeError('STOP回执300ms后未持续保持近零轮速')
        return True


def guard(latest, arrivals, now, baseline, sent, base_seq=0, stopping=False, estopped=False,
          expected_signs=(1, 1), angular_limit=100):
    for kind, ttl in (('drive', .3), ('safety', .3), ('mechanism', .5), ('system', 2.5)):
        if now - arrivals.get(kind, -1e9) >= ttl:
            raise RuntimeError(kind + '反馈缺失或过期')
    d, s, m, h = (latest[k] for k in ('drive', 'safety', 'mechanism', 'system'))
    safety_ok = (s['data_valid'] and s['di_bits'] & 0x80 and s['safety_latches'] == 1 and
                 s['blocked_directions'] == 255) if estopped else (
                     s['data_valid'] and not s['di_bits'] & 0x80 and
                     s['safety_latches'] == 0 and not s['blocked_directions'] & 15)
    if not safety_ok:
        raise RuntimeError('急停输入/锁存/全向禁止条件未满足' if estopped else '安全状态未允许底盘')
    if not (d['velocity_valid'] and d['command_tracking_valid']):
        raise RuntimeError('轮速或跟踪状态无效')
    if any(abs(d[k]) > 100 for k in ('left_mm_s', 'right_mm_s', 'feedback_linear_mm_s')):
        raise RuntimeError('实际速度超过本轮100mm/s监测边界')
    reverse_limit = -20 if stopping else -5
    if min(d[k]*sign for k,sign in zip(('left_mm_s','right_mm_s'),expected_signs)) < reverse_limit or abs(d['feedback_angular_mrad_s']) > angular_limit:
        raise RuntimeError('反馈方向或直行偏差异常')
    if not (base_seq <= d['last_exec_seq'] <= d['last_rx_seq'] <= sent):
        raise RuntimeError('序号异常或存在其他命令')
    if not (m['lift_status_valid'] and m['rotate_status_valid'] and
            m['lift_state'] == m['rotate_state'] == 1 and
            m['lift_fault_code'] == m['rotate_fault_code'] == 0):
        raise RuntimeError('机构不静止、状态无效或有故障')
    if not (h['agent_online'] and h['health_valid'] and h['watchdog_unhealthy_count'] == 0):
        raise RuntimeError('Agent或系统异常')
    if baseline is not None:
        rejected_ok = h['rejected_commands'] == baseline['rejected_commands']
        if estopped:
            # A command already in DDS before input observation may be rejected
            # by the local latch. No new nonzero publication is allowed afterwards.
            rejected_ok = (h['rejected_commands'] >= baseline['rejected_commands'] and
                h['accepted_commands'] - baseline['accepted_commands'] +
                h['rejected_commands'] - baseline['rejected_commands'] <= sent - base_seq)
        if (not rejected_ok or
                not baseline['accepted_commands'] <= h['accepted_commands'] <= baseline['accepted_commands'] + sent - base_seq or
                h['light_tx_errors'] != baseline['light_tx_errors'] or
                h['reset_cause_bits'] != baseline['reset_cause_bits'] or
                h['uptime_ms'] < baseline['uptime_ms']):
            raise RuntimeError('命令计数、灯光错误或MCU运行状态异常')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--finish', choices=('ttl', 'stop'), default='ttl')
    parser.add_argument('--observe-long', action='store_true',
                        help='同速度3秒方向观察，仅允许finish=stop，最多60条非零命令')
    parser.add_argument('--start-seq', type=int, default=1,
                        help='连续会话起始序号；起始接收/执行均须为start-seq-1')
    parser.add_argument('--expected-accepted', type=int, default=0)
    parser.add_argument('--require-odom',action='store_true',help='里程计实验要求全程odom_valid')
    parser.add_argument('--case', choices=tuple(CASES), default='forward')
    parser.add_argument('--ready-file', type=Path)
    parser.add_argument('--start-file', type=Path)
    args = parser.parse_args()
    if bool(args.ready_file) != bool(args.start_file):
        parser.error('本地开始门两个文件必须配对')
    if args.ready_file and (args.ready_file.exists() or args.start_file.exists()):
        parser.error('禁止复用旧开始门文件')
    if args.case != 'forward' and args.finish != 'stop':
        parser.error('倒车/转向必须主动STOP，保留TTL兜底')
    linear, angular, signs = CASES[args.case]
    if args.observe_long and args.finish != 'stop':
        parser.error('3秒观察必须显式指定finish=stop')
    pulse_seconds = 3.0 if args.observe_long else PULSE_SECONDS
    max_frames = 60 if args.observe_long else MAX_FRAMES
    if not 1 <= args.start_seq <= 0xffffffff - max_frames - 2 or args.expected_accepted < 0:
        parser.error('起始序号须为正并预留脉冲/停车序号；接受计数不得为负')
    # Delayed ROS imports allow offline guard tests and CLI inspection.
    import rclpy
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
    from amr_msgs.msg import MotionCommand, SystemStatus, SafetyState, MechanismState

    args.out.parent.mkdir(parents=True, exist_ok=True)
    with args.out.open('x', encoding='utf-8', buffering=1) as output:
        rclpy.init()
        node = rclpy.create_node('amr_raised_wheel_probe')
        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT,
                         durability=DurabilityPolicy.VOLATILE)
        latest, arrivals, rows, counts = {}, {}, [], {}
        baseline = None
        base_seq = args.start_seq - 1
        seq = base_seq
        pulse_started = None
        stopped = False
        stop_settle = None
        last_settle_arrival = None
        token = secrets.token_hex(16)

        def status(state, detail):
            if args.ready_file is None:
                return
            temporary = args.ready_file.with_suffix('.tmp')
            temporary.write_text(json.dumps(dict(token=token,state=state,detail=detail),ensure_ascii=False),encoding='utf-8')
            temporary.replace(args.ready_file)

        def record(kind, **fields):
            row = dict(kind=kind, monotonic=time.monotonic(), **fields)
            output.write(json.dumps(row, ensure_ascii=False, default=int) + '\n')
            return row

        def received(kind, message):
            fields = {k: getattr(message, k) for k in message.get_fields_and_field_types()}
            fields = {k: list(v) if hasattr(v, '__len__') and not isinstance(v, str) else v
                      for k, v in fields.items()}
            latest[kind] = fields
            arrivals[kind] = time.monotonic()
            counts[kind] = counts.get(kind, 0) + 1
            row = record(kind, **fields)
            if kind == 'drive':
                rows.append(row)

        subscriptions = [node.create_subscription(cls, '/' + topic,
                lambda msg, kind=kind: received(kind, msg), qos)
            for kind, topic, cls in (('drive', 'system_status', SystemStatus),
                ('safety', 'safety_state', SafetyState), ('mechanism', 'mechanism_state', MechanismState),
                ('system', 'system_status', SystemStatus))]
        pub = node.create_publisher(MotionCommand, '/motion_cmd', qos)

        def checked_spin(seconds):
            nonlocal last_settle_arrival
            deadline = time.monotonic() + seconds
            while time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=.01)
                now = time.monotonic()
                settling = stop_settle.observe(latest['drive'], arrivals['drive'], now) if stop_settle else False
                case_guard(latest, arrivals, now, baseline, seq, base_seq, args.case, settling)
                if args.require_odom and not latest['drive']['odom_valid']:
                    raise RuntimeError('本轮要求连续有效里程计，odom_valid为false')
                if pulse_started is None and any(latest['drive'][k] != 0 for k in
                        ('left_mm_s','right_mm_s','feedback_linear_mm_s','feedback_angular_mrad_s')):
                    raise RuntimeError('开始前未保持有效零速')
                if settling and arrivals['drive'] != last_settle_arrival:
                    last_settle_arrival = arrivals['drive']
                    record('stop_settle_sample', rx=latest['drive']['last_rx_seq'],
                           left=latest['drive']['left_mm_s'], right=latest['drive']['right_mm_s'],
                           since_ack_s=now-stop_settle.ack_at)
                if node.count_publishers('/motion_cmd') != 1 or not pub.get_subscription_count():
                    raise RuntimeError('运动发布者不唯一或STM32订阅消失')

        def send(speed, stop=False):
            nonlocal seq
            seq += 1
            message = MotionCommand()
            message.seq = seq
            message.stamp.sec, message.stamp.nanosec = divmod(node.get_clock().now().nanoseconds, 1000000000)
            message.valid_for_ms = TTL_MS if not stop else 200
            message.linear_mm_s = speed
            message.angular_mrad_s = 0 if stop else angular
            message.mode = 0 if stop else 1
            message.enable = not stop
            record('sent', seq=seq, speed=speed, angular=message.angular_mrad_s, mode=message.mode,
                   enable=message.enable, ttl=message.valid_for_ms)
            pub.publish(message)

        try:
            deadline = time.monotonic() + 20
            while time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=.1)
                if len(latest) == 4 and pub.get_subscription_count() and node.count_publishers('/motion_cmd') == 1:
                    break
            case_guard(latest, arrivals, time.monotonic(), None, base_seq, base_seq, args.case)
            if any(latest['drive'][k] != 0 for k in ('left_mm_s', 'right_mm_s', 'feedback_linear_mm_s', 'feedback_angular_mrad_s')):
                raise RuntimeError('起始速度必须为零')
            baseline = dict(latest['system'])
            if baseline['accepted_commands'] != args.expected_accepted or baseline['rejected_commands'] != 0:
                raise RuntimeError('起始命令计数不符合本轮已确认基线')
            checked_spin(2)
            if any(r[k] != 0 for r in rows for k in ('left_mm_s', 'right_mm_s')):
                raise RuntimeError('预检期间并非连续静止')
            record('baseline', **baseline)
            record('limits', speed=linear, angular=angular, case=args.case, expected_signs=signs,
                   pulse_seconds=pulse_seconds, max_nonzero_frames=max_frames, ttl_ms=TTL_MS, finish=args.finish)
            if args.ready_file:
                from raised_estop_probe import start_requested
                status('ready','方向测试预检通过，等待本地5秒倒计时开始')
                print('READY: awaiting local start; wheels remain stopped',flush=True)
                deadline = time.monotonic()+120
                heartbeat = 0
                while time.monotonic() < deadline:
                    checked_spin(.1)
                    if start_requested(args.start_file,token):
                        break
                    if time.monotonic()-heartbeat >= .5:
                        status('ready','等待本地开始；当前仍静止')
                        heartbeat = time.monotonic()
                else:
                    raise RuntimeError('等待开始超时，未启动运动')
                case_guard(latest,arrivals,time.monotonic(),baseline,seq,base_seq,args.case)
                record('local_start_accepted')
            pulse_started = time.monotonic()
            status('moving','低速方向测试进行中，异常立即按急停')
            while seq - base_seq < max_frames and time.monotonic() < pulse_started + pulse_seconds:
                due = pulse_started + (seq - base_seq) * PERIOD
                checked_spin(max(0, due - time.monotonic()))
                if time.monotonic() >= pulse_started + pulse_seconds:
                    break
                if time.monotonic() - due > PERIOD:
                    raise RuntimeError('发送调度落后，停止刷新')
                case_guard(latest, arrivals, time.monotonic(), baseline, seq, base_seq, args.case)
                send(linear)
            if args.finish == 'stop':
                send(0, stop=True)
                stop_settle = StopSettle(seq, time.monotonic(), signs)
            cut_at = time.monotonic()
            record('refresh_stopped', finish=args.finish, last_seq=seq,
                   pulse_duration_s=cut_at-pulse_started)
            checked_spin(3)
            moving = [r for r in rows if pulse_started + .3 <= r['monotonic'] < cut_at]
            reached = [r for r in moving if reached_direction(r,args.case)]
            if len(reached) < 5:
                raise RuntimeError('未获得足够的双轮及车体反馈方向证据')
            recent = [r for r in rows if r['monotonic'] >= time.monotonic() - .5]
            if len(recent) < 10 or any(abs(r[k]) > 2 for r in recent for k in ('left_mm_s', 'right_mm_s')):
                raise RuntimeError('停车后未获得连续有效近零反馈')
            if latest['drive']['last_rx_seq'] != seq or latest['drive']['last_exec_seq'] != seq:
                raise RuntimeError('最终命令未确认两側实际提交成功')
            if latest['system']['accepted_commands'] < 1:
                raise RuntimeError('未确认命令接受')
            stopped = True
            if stop_settle is not None:
                record('stop_settle_summary', worst_left=stop_settle.worst_left,
                       worst_right=stop_settle.worst_right, stop_seq=stop_settle.seq,
                       note='架空实验判据；负值保留，未修改STM32控制或驱动器参数')
            record('finished', counts=counts, latest=latest, moving_samples=len(reached),
                   case=args.case,
                   stopping_note='架空反馈结果不代表地面制动性能')
            print('PASS: bounded raised-wheel pulse, both wheels responded and stopped', flush=True)
            status('finished',('方向遥测与主动STOP通过' if args.finish == 'stop' else '方向遥测与TTL到期停车通过')+
                   '；等待实物确认，不自动进行下一轮')
        except Exception as error:
            record('failed', error=str(error), latest=latest)
            status('failed',str(error))
            raise
        finally:
            if pulse_started is not None and not stopped:
                # No retry and no nonzero refresh, even when telemetry is lost.
                try:
                    send(0, stop=True)
                    record('cleanup_observation_started', stop_seq=seq,
                           note='异常后的1秒只读反馈；不再发送命令或改变失败结论')
                    observe_until=time.monotonic()+1.0
                    while time.monotonic()<observe_until:
                        rclpy.spin_once(node, timeout_sec=.02)
                    record('cleanup_observation_finished', latest=latest)
                except Exception as error:
                    record('cleanup_stop_failed', error=str(error))
            node.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    main()
