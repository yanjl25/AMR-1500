#!/usr/bin/env python3
"""Reusable wheels-raised velocity test. Default is a plan, never a ROS publisher.

Execution requires a matching commissioning manifest and a local START for each
step. Uses /cmd_vel only; does not reset, HOME, clear a fault or start an Agent.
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
from pathlib import Path
import statistics
import signal
import time
import uuid


class TestAbort(RuntimeError):
    pass


def plan(speed=None, hold=2.0):
    values = [v for x in (0.02, 0.5, 1.0) for v in (x, -x)] if speed is None else [speed]
    if not math.isfinite(hold) or not 0.2 <= hold <= 2.0:
        raise ValueError('每段目标保持时间必须在0.2..2秒，默认2秒')
    if any(not math.isfinite(v) or not 0 < abs(v) <= 1.0 for v in values):
        raise ValueError('线速度必须为非零有限值，范围±1m/s')
    return [dict(speed_m_s=v, ramp_s=abs(v)/0.6, hold_s=hold) for v in values]


def require_graph(nodes, endpoints, own_name):
    if nodes.count(('amr_drive', '/')) != 1:
        raise TestAbort('amr_drive必须恰好一个；先清理重复实体')
    for topic in ('/cmd_vel', '/mechanism_cmd'):
        if any(name != own_name for name in endpoints[topic]['publishers']):
            raise TestAbort(topic + '存在其他发布者')
        if endpoints[topic]['subscribers'] != ['amr_drive']:
            raise TestAbort(topic + '必须恰好一个amr_drive订阅者')
    if endpoints['/wheel/odom']['publishers'] != ['amr_drive']:
        raise TestAbort('wheel/odom必须恰好一个amr_drive发布端')
    if endpoints['/motion_cmd']['subscribers']:
        raise TestAbort('仍存在旧motion_cmd订阅端')


def require_states(latest, received, now, build_id, *, allowed_rotate_speed=0.):
    for key, timeout in [('diag', 2.5), ('safety', .3), ('mechanism', .3), ('battery', .7), ('odom', .25)]:
        if key not in latest or now-received[key] > timeout:
            raise TestAbort(key + '无新鲜接收样本')
    d, s, m, b, o = (latest[k] for k in ('diag', 'safety', 'mechanism', 'battery', 'odom'))
    if d.interface_version != 401 or d.build_id != build_id:
        raise TestAbort('固件版本/build_id不匹配')
    if not s.data_valid or any((s.estop_latched, s.bumper_front_latched, s.bumper_rear_latched,
                                      s.bms_offline_latched, s.low_battery_latched,
                                      s.chassis_forward_blocked, s.chassis_reverse_blocked,
                                      s.chassis_cw_blocked, s.chassis_ccw_blocked)):
        raise TestAbort('本地安全禁止或锁存')
    if not b.data_valid or not b.bms_online or b.charging or b.sample_age_ms >= 3000:
        raise TestAbort('BMS无效/失联/充电')
    if m.init_state != 4 or not m.motion_allowed or not m.lift_referenced or not m.rotate_referenced:
        raise TestAbort('机构未完成本地顺序回零或运动未放行')
    if m.lift_sample_age_ms >= 100 or m.rotate_sample_age_ms >= 100:
        raise TestAbort('机构反馈陈旧')
    if not (m.lift_velocity_valid and m.rotate_velocity_valid) or abs(m.lift_velocity) > .002 or abs(m.rotate_velocity) > allowed_rotate_speed+.02:
        raise TestAbort('机构速度无效或机构发生非预期运动')
    if o.header.frame_id != 'odom' or o.child_frame_id != 'base_link':
        raise TestAbort('里程计坐标不匹配')
    v, w = o.twist.twist.linear.x, o.twist.twist.angular.z
    if not math.isfinite(v) or not math.isfinite(w) or abs(v) > 1.2 or abs(w) > .1:
        raise TestAbort('实际速度非有限、超测试保护阈值或出现非预期转动')


class Runner:
    def __init__(self, manifest, out):
        import rclpy
        from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
        from geometry_msgs.msg import Twist
        from nav_msgs.msg import Odometry
        from amr_msgs.msg import FirmwareDiagnostics, SafetyState, MechanismState, BatteryState
        from rosidl_runtime_py.convert import message_to_ordereddict
        self.rclpy, self.Twist, self.convert = rclpy, Twist, message_to_ordereddict
        self.build_id = int(manifest['build_id'], 0)
        self.log = out.open('x', encoding='utf-8')
        self.latest, self.received, self.last_stamps = {}, {}, {}
        self.last_uptime = None
        self.bad = None
        self.pub = None
        rclpy.init()
        self.name = 'amr_velocity_test_' + uuid.uuid4().hex[:8]
        self.node = rclpy.create_node(self.name)
        self.qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                              durability=DurabilityPolicy.VOLATILE)
        self.subs = []
        self.specs = [('safety', '/safety_state', SafetyState), ('mechanism', '/mechanism_state', MechanismState),
                      ('battery', '/battery_state', BatteryState), ('odom', '/wheel/odom', Odometry)]
        self.subs.append(self.node.create_subscription(FirmwareDiagnostics, '/firmware_diagnostics',
                                                       self.callback('diag'), self.qos))
        self.event('manifest', manifest)

    def event(self, key, value):
        self.log.write(json.dumps(dict(monotonic_s=time.monotonic(), kind=key, data=value), ensure_ascii=False)+'\n')
        self.log.flush()

    def callback(self, key):
        def receive(msg):
            now = time.monotonic()
            self.event(key, self.convert(msg))
            if key == 'diag':
                if msg.interface_version != 401 or msg.build_id != self.build_id:
                    self.bad = '诊断版本不匹配'
                    return
                if self.last_uptime is not None and not 0 < (msg.uptime_ms-self.last_uptime) % 2**32 < 2**31:
                    self.bad = 'STM32复位或诊断时间不推进'
                    return
                self.last_uptime = msg.uptime_ms
            if key == 'odom':
                stamp = msg.header.stamp.sec*10**9 + msg.header.stamp.nanosec
                if stamp <= self.last_stamps.get(key, 0):
                    self.bad = '里程计时间倒退或重复'
                    return
                self.last_stamps[key] = stamp
            self.latest[key], self.received[key] = msg, now
        return receive

    def pump(self, seconds):
        end = time.monotonic()+seconds
        while time.monotonic() < end:
            self.rclpy.spin_once(self.node, timeout_sec=.01)
            if self.bad:
                raise TestAbort(self.bad)

    def graph(self):
        nodes = self.node.get_node_names_and_namespaces()
        ep = {}
        for t in ('/cmd_vel', '/mechanism_cmd', '/wheel/odom', '/motion_cmd'):
            ep[t] = dict(publishers=[x.node_name for x in self.node.get_publishers_info_by_topic(t)],
                         subscribers=[x.node_name for x in self.node.get_subscriptions_info_by_topic(t)])
        require_graph(nodes, ep, self.name)
        return ep

    def check(self):
        if self.bad:
            raise TestAbort(self.bad)
        require_states(self.latest, self.received, time.monotonic(), self.build_id)

    def discover(self):
        self.pump(3.2)
        self.graph()  # No altered-layout state subscription before graph/identity checks.
        if 'diag' not in self.latest:
            raise TestAbort('未收到匹配固件诊断')
        for key, topic, kind in self.specs:
            self.subs.append(self.node.create_subscription(kind, topic, self.callback(key), self.qos))
        self.pump(1.2)
        self.check()

    def send(self, speed):
        msg = self.Twist()
        msg.linear.x = float(speed)
        self.pub.publish(msg)
        self.event('command', dict(linear_x=speed, angular_z=0.0))

    def stopped(self, timeout=5.0):
        start, quiet = time.monotonic(), None
        last_send = -math.inf
        while time.monotonic()-start < timeout:
            now = time.monotonic()
            if now-last_send >= .095:
                self.send(0)
                last_send = now
            self.pump(.01)
            self.check()
            v = abs(self.latest['odom'].twist.twist.linear.x)
            if v <= .002:
                quiet = now if quiet is None else quiet
                if now-quiet >= .5:
                    return time.monotonic()-start
            else:
                quiet = None
        raise TestAbort('发零速后5秒仍未确认停稳')

    def step(self, item):
        self.pump(1.2)
        self.graph()
        self.check()
        if abs(self.latest['odom'].twist.twist.linear.x) > .002:
            raise TestAbort('步骤开始前底盘未静止')
        if self.pub is None:
            self.pub = self.node.create_publisher(self.Twist, '/cmd_vel', self.qos)
            self.pump(.5)
            self.graph()
        self.stopped()
        start = last_send = time.monotonic()
        next_graph = start
        last_send -= .1
        samples = []
        last_sample = None
        hold_at = None
        try:
            while True:
                now = time.monotonic()
                elapsed = now-start
                if hold_at is not None and now-hold_at >= item['hold_s']:
                    break
                if elapsed > item['ramp_s']+item['hold_s']+.5:
                    raise TestAbort('步骤执行超过有界时长')
                self.check()
                observed = self.latest['odom'].twist.twist.linear.x
                if observed*math.copysign(1, item['speed_m_s']) < -.002:
                    raise TestAbort('实测速方向与本段命令相反')
                if hold_at is not None and now-hold_at > 1 and abs(observed) < min(.005,abs(item['speed_m_s'])/2):
                    raise TestAbort('目标保持1秒仍未观察到对应运动')
                if now-last_send > .25:
                    raise TestAbort('发布调度中断超过250ms')
                if now-last_send >= .095:
                    speed = math.copysign(min(abs(item['speed_m_s']), elapsed*.6), item['speed_m_s'])
                    self.send(speed)
                    last_send = now
                    if abs(speed) == abs(item['speed_m_s']) and hold_at is None:
                        hold_at = now
                        self.event('hold_started', item)
                self.pump(.01)
                if hold_at is not None and self.received['odom'] != last_sample:
                    samples.append(self.latest['odom'].twist.twist.linear.x)
                    last_sample = self.received['odom']
                if now >= next_graph:
                    self.graph()
                    next_graph = now+1
            zero_start = time.monotonic()
            self.send(0)
            stop_s = self.stopped()
            result = dict(**item, zero_command_at=zero_start, stop_observation_s=stop_s,
                          stop_definition='|wheel odom v| <=0.002m/s continuously .5s; includes .5s confirmation',
                          observed_min=min(samples), observed_max=max(samples), observed_mean=statistics.mean(samples),
                          status='completed_measurement_not_accuracy_acceptance')
            self.event('step_result', result)
            print(json.dumps(result, ensure_ascii=False), flush=True)
        finally:
            if self.pub is not None:
                self.send(0)

    def close(self, flush_zero=True):
        try:
            if self.pub is not None and flush_zero:
                # Best-effort bounded zero flush; a lost link still depends on MCU's guard.
                for _ in range(5):
                    self.send(0)
                    self.rclpy.spin_once(self.node, timeout_sec=.05)
                    time.sleep(.05)
        finally:
            self.node.destroy_node()
            self.rclpy.shutdown()
            self.log.close()


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--execute', action='store_true')
    p.add_argument('--manifest', type=Path)
    p.add_argument('--out', type=Path)
    p.add_argument('--speed', type=float, help='单段m/s；省略则依次±0.02、±0.5、±1')
    p.add_argument('--hold', type=float, default=2)
    a = p.parse_args(argv)
    try:
        steps = plan(a.speed, a.hold)
    except ValueError as e:
        p.error(str(e))
    if not a.execute:
        print(json.dumps(dict(mode='plan_only_no_ROS', steps=steps, ramp_m_s2=.6), ensure_ascii=False, indent=2))
        return 0
    if not a.manifest or not a.out:
        p.error('执行必须提供--manifest和不重复的--out')
    manifest = json.loads(a.manifest.read_text(encoding='utf-8'))
    if manifest.get('profile') != 'raised-speed-test' or manifest.get('chassis_limit_m_s') != 1.0:
        p.error('只接受明确的1m/s架空验证固件清单；不能使用旧0.1m/s固件')
    if not 0 < int(manifest['build_id'], 0) <= 0xffffffff:
        p.error('build_id必须为清单中非零uint32十六进制字符串')
    def terminate(*_):
        raise KeyboardInterrupt('收到终止信号')
    signal.signal(signal.SIGTERM, terminate)
    r = None
    try:
        r = Runner(manifest, a.out)
        r.discover()
        for i, step in enumerate(steps, 1):
            print(f'第{i}/{len(steps)}段 {step["speed_m_s"]:+g}m/s，0.6m/s²升速后保持{step["hold_s"]}秒。', flush=True)
            if input('确认空载、车轮架空支撑固定、机构无遮挡、其他控制端停止且可随时急停；输入START开始本段：').strip() != 'START':
                raise TestAbort('操作者未输入START，停止且不重试')
            r.step(step)
        r.event('result', dict(status='completed_measurements', motion_accuracy_acceptance='pending'))
        return 0
    except (Exception, KeyboardInterrupt) as e:
        if r is not None:
            r.event('abort', dict(reason=str(e)))
        print('已中止，不自动重试：'+str(e), flush=True)
        return 2
    finally:
        if r is not None:
            r.close()


if __name__ == '__main__':
    raise SystemExit(main())
