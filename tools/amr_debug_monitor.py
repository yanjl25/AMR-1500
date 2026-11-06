#!/usr/bin/env python3
"""AMR 0.4.1只读监视；先核对独立诊断，再订阅可能改变布局的状态。"""
import argparse
import json
from pathlib import Path
import time


class VersionGate:
    """No ROS dependency: reject wrong builds, frozen/replayed samples and resets."""
    def __init__(self, build_id, timeout=3.0):
        self.build_id, self.timeout = build_id, timeout
        self.uptime, self.at, self.open = None, None, False

    def accept(self, version, build_id, uptime, now):
        matches = version == 401 and build_id == self.build_id
        advancing = self.uptime is None or 0 < (uptime - self.uptime) % 2**32 < 2**31
        if not matches or not advancing:
            self.open = False
            return False
        self.uptime, self.at, self.open = uptime, now, True
        return True

    def fresh(self, now):
        if self.at is None or now - self.at >= self.timeout:
            self.open = False
        return self.open


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--build-id', type=lambda value: int(value, 0), required=True,
                        help='交付清单build_id，例如0x1234abcd')
    parser.add_argument('--seconds', type=float, default=60)
    parser.add_argument('--observe-commands', action='store_true',
                        help='只读记录/cmd_vel与/mechanism_cmd，用于对照命令和实际反馈；不发布命令')
    parser.add_argument('--out', type=Path, required=True, help='新的JSONL记录文件')
    args = parser.parse_args(argv)
    if not 0 <= args.build_id <= 0xffffffff or not 1 <= args.seconds <= 86401:
        parser.error('build-id范围0..uint32，seconds范围1..86401')
    if args.out.exists():
        parser.error('输出文件已存在；请选择新文件，防止覆盖证据')
    try:
        import rclpy
        from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
        from rosidl_runtime_py.convert import message_to_ordereddict
        from amr_msgs.msg import FirmwareDiagnostics
    except ImportError as exc:
        raise SystemExit('缺少配套ROS 2 Humble / amr_msgs 0.4.1环境；请使用amr-debug容器或source新版SDK。') from exc
    # FirmwareDiagnostics is a new topic/type. Never subscribe old same-name
    # SystemStatus/MechanismState before this distinct version gate succeeds.
    rclpy.init()
    node = rclpy.create_node('amr_debug_readonly')
    qos = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST,
                     reliability=ReliabilityPolicy.BEST_EFFORT,
                     durability=DurabilityPolicy.VOLATILE)
    command_qos = QoSProfile(depth=64, history=HistoryPolicy.KEEP_LAST,
                             reliability=ReliabilityPolicy.BEST_EFFORT,
                             durability=DurabilityPolicy.VOLATILE)
    gate, subs, counts = VersionGate(args.build_id), {}, {}
    started = time.monotonic()
    good_diagnostics = 0
    args.out.parent.mkdir(parents=True, exist_ok=True)
    with args.out.open('x', encoding='utf-8') as record:
        def save(topic, msg):
            counts[topic] = counts.get(topic, 0) + 1
            record.write(json.dumps({'monotonic_s': time.monotonic(), 'topic': topic,
                                     'message': message_to_ordereddict(msg)}, ensure_ascii=False) + '\n')
            record.flush()

        def close_states():
            for subscription in list(subs.values()):
                node.destroy_subscription(subscription)
            subs.clear()

        def open_states():
            from amr_msgs.msg import MechanismState, SystemStatus, SafetyState, BatteryState
            from nav_msgs.msg import Odometry
            topics = [('/mechanism_state', MechanismState), ('/system_status', SystemStatus),
                                ('/safety_state', SafetyState), ('/battery_state', BatteryState),
                                ('/wheel/odom', Odometry)]
            if args.observe_commands:
                from geometry_msgs.msg import Twist
                from amr_msgs.msg import MechanismCommand
                topics += [('/cmd_vel', Twist), ('/mechanism_cmd', MechanismCommand)]
            for topic, kind in topics:
                def receive(msg, topic=topic):
                    if gate.fresh(time.monotonic()):
                        save(topic, msg)
                subscription_qos = command_qos if topic in ('/cmd_vel', '/mechanism_cmd') else qos
                subs[topic] = node.create_subscription(kind, topic, receive, subscription_qos)

        def diagnostic(msg):
            nonlocal good_diagnostics
            save('/firmware_diagnostics', msg)
            if gate.accept(msg.interface_version, msg.build_id, msg.uptime_ms, time.monotonic()):
                good_diagnostics += 1
                if not subs:
                    open_states()
                    print(f'接口已核对：0.4.1，build_id=0x{msg.build_id:08x}；开始只读记录', flush=True)
            else:
                close_states()
                print('接口版本/构建标识或运行时间不匹配；已关闭状态订阅', flush=True)

        diagnostic_sub = node.create_subscription(FirmwareDiagnostics, '/firmware_diagnostics', diagnostic, qos)
        print('等待配套固件诊断；本工具不发布运动命令、不启动Agent。', flush=True)
        try:
            while rclpy.ok() and time.monotonic() - started < args.seconds:
                rclpy.spin_once(node, timeout_sec=0.1)
                if subs and not gate.fresh(time.monotonic()):
                    close_states()
                    print('诊断超过3秒未推进；已关闭状态订阅', flush=True)
        finally:
            close_states()
            node.destroy_subscription(diagnostic_sub)
            node.destroy_node()
            rclpy.shutdown()
        record.write(json.dumps({'summary': {'counts': counts, 'good_diagnostics': good_diagnostics,
                                             'scope': 'read_only_observation_not_motion_acceptance'}}, ensure_ascii=False) + '\n')
    return 0 if good_diagnostics >= 2 and counts.get('/mechanism_state', 0) and counts.get('/system_status', 0) else 2


if __name__ == '__main__':
    raise SystemExit(main())
