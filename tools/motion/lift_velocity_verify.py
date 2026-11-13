#!/usr/bin/env python3
"""Empty-load lift Topic check. Default is read-only; --execute sends lift speed.

Run only after physical clearance and explicit operator start. Uses the existing
Agent, never resets/clears faults/starts HOME. Startup HOME is observed separately.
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
from amr_velocity_test import Runner, TestAbort


class LiftRunner(Runner):
    def __init__(self, manifest, out):
        super().__init__(manifest, out)
        from amr_msgs.msg import MechanismCommand
        from geometry_msgs.msg import Twist
        self.Command = MechanismCommand
        self.expected_command = None
        self.external = False
        self.mode = 'held'
        self.subs.append(self.node.create_subscription(
            MechanismCommand, '/mechanism_cmd', self.commands, self.qos))
        self.subs.append(self.node.create_subscription(
            Twist, '/cmd_vel', self.chassis_commands, self.qos))

    def commands(self, msg):
        # The installed Humble rclpy invokes callbacks with the message only.
        # Exclusivity is established by pausing the known RK process and graph
        # qualification; unexpected traffic/values still abort this trial.
        if self.expected_command is None or (msg.lift_velocity,msg.rotate_velocity) != self.expected_command:
            self.external = True
            self.event('foreign_command', self.convert(msg))

    def chassis_commands(self, msg):
        self.external = True
        self.event('foreign_chassis_command', self.convert(msg))

    def graph(self):
        nodes = self.node.get_node_names_and_namespaces()
        if nodes.count(('amr_drive', '/')) != 1:
            raise TestAbort('需要恰好一个amr_drive；禁止用旧会话完成测试')
        for topic in ('/mechanism_state', '/firmware_diagnostics', '/wheel/odom'):
            if [x.node_name for x in self.node.get_publishers_info_by_topic(topic)] != ['amr_drive']:
                raise TestAbort(topic+'发布端不唯一')
        if self.node.get_publishers_info_by_topic('/cmd_vel'):
            raise TestAbort('底盘存在其他命令发布者')
        names=[x.node_name for x in self.node.get_publishers_info_by_topic('/mechanism_cmd')]
        if any(x not in ('mechanism_controller',self.name) for x in names) or names.count('mechanism_controller')>1:
            raise TestAbort('机构存在未知命令发布者')
        # The paused RK controller can remain discoverable. Any sample from it
        # (even zero) aborts this trial through the command observer above.
        if self.external:
            raise TestAbort('检测到其他控制源发布，测试中止')

    def check(self):
        if self.bad or self.external:
            raise TestAbort(self.bad or '有其他控制源发布命令')
        now = time.monotonic()
        for key, ttl in [('diag', 2.5), ('safety', .3), ('mechanism', .3), ('battery', .7), ('odom', .3)]:
            if key not in self.latest or now-self.received[key] >= ttl:
                raise TestAbort(key+'接收超时')
        d,s,m,b,o = (self.latest[k] for k in ('diag','safety','mechanism','battery','odom'))
        if d.interface_version != 401 or d.build_id != self.build_id or not s.data_valid:
            raise TestAbort('固件或安全输入无效')
        if not b.data_valid or not b.bms_online or b.charging:
            raise TestAbort('BMS禁止动作')
        if abs(o.twist.twist.linear.x) > .002 or abs(o.twist.twist.angular.z) > .02:
            raise TestAbort('车轮非预期运动')
        if m.lift_sample_age_ms >= 100 or m.rotate_sample_age_ms >= 100:
            raise TestAbort('机构反馈陈旧')
        if m.lift_fault_code or m.rotate_fault_code or d.watchdog_unhealthy_count:
            raise TestAbort('驱动或任务故障')
        if self.mode == 'held':
            if not s.estop_pressed or not s.estop_latched or d.startup_permits:
                raise TestAbort('需要保持急停且许可为0')
            return
        if s.estop_pressed or any((s.estop_latched, s.bumper_front_latched,
                s.bumper_rear_latched, s.bms_offline_latched, s.low_battery_latched)):
            raise TestAbort('安全锁存或急停')
        if self.mode == 'home':
            if m.init_state == 5:
                raise TestAbort('本地回零进入故障态')
            return
        if m.init_state != 4 or not m.motion_allowed or not all((m.lift_referenced,
                m.rotate_referenced, m.lift_position_valid, m.rotate_position_valid,
                m.lift_velocity_valid, m.rotate_velocity_valid)):
            raise TestAbort('机构未就绪或参考丢失')
        if not -.002 <= m.lift_height <= .035 or abs(m.lift_velocity) > .015:
            raise TestAbort('超出本轮短程高度/速度范围')
        if abs(m.rotate_velocity) > .02:
            raise TestAbort('旋转非预期运动')

    def send(self, speed):
        msg = self.Command()
        msg.lift_velocity = float(speed)
        msg.rotate_velocity = 0.0
        self.expected_command=(msg.lift_velocity,msg.rotate_velocity)
        self.pub.publish(msg)
        self.event('command', dict(lift_velocity=speed, rotate_velocity=0.0))

    def quiet(self, seconds=2.0):
        """Observe only: do not send a zero that could hide the idle stop."""
        deadline = time.monotonic()+seconds
        while time.monotonic() < deadline:
            self.pump(.01)
            self.check()
        m,d = self.latest['mechanism'],self.latest['diag']
        if abs(m.lift_velocity) > .0001 or abs(m.rotate_velocity) > .02:
            raise TestAbort('停发后未确认零速')
        if d.command_timeout_bits:
            raise TestAbort('正常停发产生超时报警')

    def pulse(self, speed, seconds):
        self.check()
        start_height = self.latest['mechanism'].lift_height
        start = last = time.monotonic()
        last -= .1
        while time.monotonic()-start < seconds:
            self.check()
            now = time.monotonic()
            if now-last >= .099:
                self.send(speed)
                last = now
            self.pump(.005)
        # No STOP here: this is the actual 300ms silence-stop test.
        self.event('stop_refresh', dict(last_send_s=last, speed=speed))
        self.quiet(2.0)
        end_height = self.latest['mechanism'].lift_height
        delta = end_height-start_height
        if speed > 0 and delta < .001:
            raise TestAbort('上升没有可确认的正位移')
        if speed < 0 and delta > -.001:
            raise TestAbort('下降没有可确认的负位移')
        self.event('pulse_pass', dict(speed=speed, delta_m=delta,
            height_m=end_height, referenced=True, init_state=4))
        print('PULSE_PASS', speed, round(delta*1000,3), 'mm', flush=True)

    def exercise(self):
        self.mode = 'exercise'
        self.check()
        self.graph()
        from amr_msgs.msg import MechanismCommand
        self.pub = self.node.create_publisher(MechanismCommand, '/mechanism_cmd', self.qos)
        self.pump(.5)
        endpoints = [x for x in self.node.get_publishers_info_by_topic('/mechanism_cmd')
                     if x.node_name == self.name]
        if len(endpoints) != 1:
            raise TestAbort('无法核对测试发布者身份')
        self.quiet(.5)
        rejected = self.latest['diag'].command_rejected_count[1]
        resets = self.latest['diag'].reset_accepted
        self.pulse(.01, 3.0)
        self.pulse(-.01, 3.0)
        self.quiet(3.0)
        d = self.latest['diag']
        if d.command_rejected_count[1] != rejected or d.reset_accepted != resets:
            raise TestAbort('存在命令拒绝或意外人工复位')
        self.event('exercise_pass', dict(up_down=True, idle_alarm=False,
            references_preserved=True, no_IN03_between_pulses=True))


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--mode', choices=['held','home','exercise'], default='held')
    p.add_argument('--execute', action='store_true')
    p.add_argument('--build-id', required=True)
    p.add_argument('--out', type=Path, required=True)
    a = p.parse_args()
    if a.mode == 'exercise' and not a.execute:
        p.error('运动模式需要--execute及现场启动确认')
    r = LiftRunner(dict(build_id=a.build_id), a.out)
    ok = False
    try:
        r.mode = a.mode
        # Discovery is read-only, including exercise mode.
        r.pump(3.2)
        r.graph()
        for key,topic,kind in r.specs:
            r.subs.append(r.node.create_subscription(kind,topic,r.callback(key),r.qos))
        r.pump(1.2)
        r.check()
        if a.mode == 'exercise':
            r.exercise()
        elif a.mode == 'held':
            for _ in range(50):
                r.pump(.1)
                r.check()
            r.event('held_pass', dict(no_commands=True))
        else:
            deadline = time.monotonic()+160
            last_phase = None
            while time.monotonic() < deadline:
                r.pump(.02)
                r.check()
                m = r.latest['mechanism']
                if m.init_state != last_phase:
                    print('HOME_PHASE', m.init_state, m.init_reason, flush=True)
                    last_phase = m.init_state
                if m.init_state == 4 and m.lift_referenced and m.rotate_referenced:
                    r.mode = 'exercise'
                    r.quiet(5.0)
                    r.event('home_pass', dict(height_m=m.lift_height, angle_rad=m.rotate_angle))
                    break
            else:
                raise TestAbort('等待本地HOME超时')
        ok = True
        print('VERIFY_PASS', a.mode, flush=True)
    except Exception as exc:
        r.event('abort', dict(error=str(exc)))
        print('VERIFY_ABORT', str(exc), flush=True)
    finally:
        r.close(flush_zero=r.pub is not None)
    return 0 if ok else 1


if __name__ == '__main__':
    raise SystemExit(main())
