#!/usr/bin/env python3
"""Empty-load six-step demo. Default prints plan; --execute waits for local START.
Uses existing MotionCommand, /wheel/odom and standard Lift/Rotate Actions.
Does not flash/reset hardware, clear latches, retry goals or stop a shared Agent.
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
from collections import deque
import json
import math
from pathlib import Path
import time
import uuid

from amr_demo_plan import (DemoConfig, DemoError, OdomProgress, CommandProgress, check_result,
                           check_states, check_tray_turn, describe, limit_complete,
                           require, tray_targets)


class Demo:
    def __init__(self, args, cfg):
        # A new SDK must not launch a legacy Action client or command publisher.
        from importlib.util import find_spec
        if find_spec('amr_msgs.msg._firmware_diagnostics') is not None:
            raise SystemExit('六步演示仅支持0.3.0 Action固件；当前为0.4.0速度Topic，禁止运行旧演示。请使用正式命令接口。')
        # ROS imports stay lazy so --dry-run and unit tests work without ROS.
        import rclpy
        from rclpy.action import ActionClient
        from rclpy.qos import qos_profile_sensor_data
        from rosidl_runtime_py.convert import message_to_ordereddict
        from amr_msgs.action import Lift, Rotate
        from amr_msgs.msg import MotionCommand, SystemStatus, SafetyState, MechanismState, BatteryState
        from nav_msgs.msg import Odometry
        from action_msgs.srv import CancelGoal
        from unique_identifier_msgs.msg import UUID
        self.ros, self.convert, self.command_type = rclpy, message_to_ordereddict, MotionCommand
        self.cancel_type, self.uuid_type = CancelGoal, UUID
        self.args, self.cfg = args, cfg
        self.latest, self.events, self.feedback, self.samples = {}, [], [], []
        self.sample_at = 0.
        self.seq, self.business_id = 0, args.first_action_id
        self.sent = deque(maxlen=512)
        self.active = None
        self.armed, self.need_lift, self.uptime = False, True, None
        self.required_endpoint = None
        rclpy.init()
        self.node = rclpy.create_node('amr_function_demo')
        self.pub = self.node.create_publisher(MotionCommand, '/motion_cmd', qos_profile_sensor_data)
        self.clients = {k: ActionClient(self.node, cls, '/' + k)
                        for k, cls in [('lift', Lift), ('rotate', Rotate)]}
        self.goal_types = {'lift': Lift.Goal, 'rotate': Rotate.Goal}
        self.subs = []
        for name, kind, topic in [('system', SystemStatus, '/system_status'),
                                   ('safety', SafetyState, '/safety_state'),
                                   ('mechanism', MechanismState, '/mechanism_state'),
                                   ('battery', BatteryState, '/battery_state'),
                                   ('odom', Odometry, '/wheel/odom')]:
            def receive(msg, key=name):
                data = self.convert(msg)
                if key == 'odom':
                    q = msg.pose.pose.orientation
                    norm = q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w
                    require(abs(norm - 1) < .02, '里程计四元数无效')
                    require(msg.header.frame_id == 'odom' and msg.child_frame_id == 'base_link',
                            '里程计坐标系不匹配')
                    stamp = msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9
                    age = self.node.get_clock().now().nanoseconds / 1e9 - stamp
                    require(0 <= age < .3, '里程计生产时间过期/超前')
                    yaw = math.atan2(2*(q.w*q.z + q.x*q.y), 1 - 2*(q.y*q.y + q.z*q.z))
                    data = dict(x=msg.pose.pose.position.x, y=msg.pose.pose.position.y,
                                yaw=yaw, stamp=stamp)
                self.latest[key] = (time.monotonic(), data)
            self.subs.append(self.node.create_subscription(kind, topic, receive, qos_profile_sensor_data))

    def event(self, kind, **data):
        row = dict(event=kind, at=time.monotonic(), **data)
        self.events.append(row)
        print(json.dumps(row, ensure_ascii=False), flush=True)
        self.save()

    def save(self):
        self.args.out.write_text(json.dumps(dict(events=self.events, feedback=self.feedback,
                                                states=self.samples), ensure_ascii=False, indent=2) + '\n',
                                 encoding='utf-8')

    def guard(self, moving='none'):
        check_states(self.latest, time.monotonic(), moving=moving, need_lift=self.need_lift,
                     required_endpoint=self.required_endpoint)
        y = self.latest['system'][1]
        if self.uptime is not None:
            require((y['uptime_ms'] - self.uptime) % 2**32 < 2**31, 'MCU重启/运行时间倒退')
        self.uptime = y['uptime_ms']
        require(self.node.count_publishers('/motion_cmd') == 1, '存在其他底盘命令发布者')
        if time.monotonic() - self.sample_at >= .2:
            self.sample_at = time.monotonic()
            self.samples.append(dict(at=self.sample_at, states={k: v[1] for k, v in self.latest.items()}))

    def spin(self, seconds=.02, moving='none', checked=True):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.ros.spin_once(self.node, timeout_sec=.01)
            if checked:
                self.guard(moving)

    def wait(self, future, seconds=5, moving='none', checked=True):
        end = time.monotonic() + seconds
        while not future.done() and time.monotonic() < end:
            self.spin(.01, moving, checked)
        require(future.done() and future.exception() is None, 'ROS服务超时或异常')
        return future.result()

    def send_velocity(self, linear=0., angular=0.):
        msg = self.command_type()
        self.seq = self.seq % 0xffffffff + 1
        msg.seq = self.seq
        msg.stamp = self.node.get_clock().now().to_msg()
        msg.valid_for_ms = 150
        msg.mode, msg.enable = 1, True  # zero = powered standstill, not drive disable
        msg.linear_mm_s = round(linear * 1000)
        msg.angular_mrad_s = round(angular * 1000)
        self.pub.publish(msg)
        self.sent.append(self.seq)

    def stop_chassis(self, checked=True, tracker=None):
        until, stable = time.monotonic() + 6, None
        while time.monotonic() < until:
            self.send_velocity()
            self.spin(.01, 'stopping', checked)
            if tracker is not None:
                tracker.update(self.latest['odom'][1])
            y = self.latest.get('system', (0, {}))[1]
            fresh = time.monotonic() - self.latest.get('system', (0, {}))[0] < .5
            stopped = fresh and y.get('velocity_valid') and y.get('left_mm_s') == y.get('right_mm_s') == 0
            stable = (stable if stable is not None else time.monotonic()) if stopped else None
            if stable is not None and time.monotonic() - stable >= .5:
                return
        raise DemoError('未确认底盘停止；请使用物理急停')

    def chassis(self, name, direction=1, turn=False):
        self.guard()
        tracker = OdomProgress(self.latest['odom'][1], turn=turn, direction=direction)
        target = 2*math.pi if turn else self.cfg.distance_m
        speed = self.cfg.angular_rad_s if turn else self.cfg.linear_m_s
        began = last_progress = time.monotonic()
        commands = CommandProgress(began)
        last_value = 0.
        rejected = self.latest['system'][1]['rejected_commands']
        self.event('step_started', name=name, target=target)
        while time.monotonic() - began < target/speed * 3 + 15:
            self.guard('chassis')
            progress = tracker.update(self.latest['odom'][1])
            remaining = target - progress
            require(remaining > -.05 if turn else remaining > -.03, '底盘越过目标包络')
            if remaining <= (.01 if turn else .005):
                break
            if progress > last_value + (.005 if turn else .002):
                last_value, last_progress = progress, time.monotonic()
            require(time.monotonic() - last_progress < 3, '底盘无进展，可能固件禁动或驱动未执行')
            system = self.latest['system'][1]
            commands.check(system, time.monotonic())
            if system['rejected_commands'] != rejected:
                self.event('command_rejection_observed', count=system['rejected_commands'],
                           last_rx_seq=system['last_rx_seq'], last_exec_seq=system['last_exec_seq'])
                rejected = system['rejected_commands']
            desired = min(speed, math.sqrt(2*.1*max(remaining, 0)))
            desired = max(.02, desired)
            self.send_velocity(0 if turn else direction*desired, desired if turn else 0)
            commands.record(self.seq, time.monotonic())
            self.spin(.01, 'chassis')
        else:
            raise DemoError('底盘动作超时')
        self.stop_chassis(tracker=tracker)
        final = tracker.update(self.latest['odom'][1])
        require(abs(final - target) <= (math.radians(3) if turn else .02), '停车后底盘终点超差')
        self.event('step_completed', name=name, measured=final)

    def action(self, axis, target, *, home=False, require_lift_endpoint=True):
        self.guard()
        self.business_id += 1
        goal = self.goal_types[axis]()
        goal.operation, goal.action_id = (0 if home else 1), self.business_id
        goal.stamp = self.node.get_clock().now().to_msg()
        goal.valid_for_ms, goal.execution_timeout_ms = 1000, 120000
        if axis == 'lift':
            goal.target_height_mm, goal.max_speed_um_s = target, self.cfg.lift_um_s
        else:
            goal.target_angle_mdeg, goal.max_speed_mdeg_s = target, self.cfg.rotate_mdeg_s
        identity = self.uuid_type(uuid=list(uuid.uuid4().bytes))
        active = dict(axis=axis, uuid=identity, handle=None, result=None,
                      feedback_at=None, began=time.monotonic())
        self.active = active  # UUID retained even if SendGoal response is lost.
        def feedback(msg):
            data = self.convert(msg.feedback)
            require(data['action_id'] == goal.action_id and not data['faults'], 'Action反馈编号/故障异常')
            active['feedback_at'] = time.monotonic()
            self.feedback.append(dict(axis=axis, at=time.monotonic(), data=data))
        handle = self.wait(self.clients[axis].send_goal_async(goal, feedback_callback=feedback,
                                                             goal_uuid=identity), moving=axis)
        active['handle'] = handle
        if not handle.accepted:
            self.active = None
            raise DemoError(f'{axis}目标拒绝，不自动重试')
        self.event('goal_accepted', axis=axis, goal=self.convert(goal))
        result_future = handle.get_result_async()
        active['result'] = result_future
        until = time.monotonic() + 125
        while not result_future.done() and time.monotonic() < until:
            self.spin(.02, axis)
            require(time.monotonic() - (active['feedback_at'] or active['began']) < .7,
                    f'{axis}动作反馈中断')
        result = self.wait(result_future, seconds=1, moving=axis)
        require(result.status == 4, f'{axis}未返回SUCCEEDED：{result.status}')
        data = self.convert(result.result)
        require(data['action_id'] == goal.action_id, 'Action结果业务编号不一致')
        check_result(axis, data, target)
        self.event('goal_completed', axis=axis, result=data)
        self.active = None
        # Allow matching state stream to catch up, then prove endpoint switch.
        end = time.monotonic() + 2
        while True:
            self.spin(.05, axis, checked=True)
            m = self.latest['mechanism'][1]
            matched = (m[f'{axis}_state'] == 1 and m[f'{axis}_homed'] and m[f'{axis}_valid'])
            if axis == 'lift' and require_lift_endpoint:
                matched = matched and limit_complete(m, target == 72)
            if matched:
                break
            require(time.monotonic() < end, f'{axis}停车/端点限位状态未匹配')
        self.spin(.5)

    def cleanup(self):
        """Only our UUID is canceled; no global cancel or Agent manipulation."""
        errors = []
        active = self.active
        try:
            self.send_velocity()  # Request wheel zero before any cancel RPC wait.
        except Exception as exc:
            errors.append(str(exc))
        if active and active['result'] is not None and active['result'].done():
            try:
                result = active['result'].result()
                require(result is not None and result.result.stopped_confirmed and
                        result.result.holding_verified, '机构终态未确认停车/保持')
            except Exception as exc:
                errors.append(str(exc))
        elif active:
            try:
                client = self.node.create_client(self.cancel_type, '/' + active['axis'] + '/_action/cancel_goal')
                require(client.wait_for_service(timeout_sec=2), 'Cancel服务不可用')
                request = self.cancel_type.Request()
                request.goal_info.goal_id = active['uuid']
                reply = self.wait(client.call_async(request), seconds=2, checked=False)
                require(reply.return_code == 0 and len(reply.goals_canceling) == 1, 'Cancel未受理')
                future = active['result']
                if future is None and active['handle'] is not None:
                    future = active['handle'].get_result_async()
                require(future is not None, '受理响应丢失，不能确认机构停车')
                result = self.wait(future, seconds=8, checked=False)
                require(result.result.stopped_confirmed and result.result.holding_verified,
                        '机构停车/保持未确认')
            except Exception as exc:
                errors.append(str(exc))
        try:
            self.stop_chassis(checked=False)
        except Exception as exc:
            errors.append(str(exc))
        self.event('cleanup', errors=errors, physical_estop_required=bool(errors))
        if errors:
            print('无法确认停车，请立即使用物理急停。', flush=True)

    def run(self):
        self.need_lift = not self.args.prepare_lift_home
        try:
            require(all(c.wait_for_server(timeout_sec=15) for c in self.clients.values()), '缺少Lift/Rotate Action')
            self.spin(3, checked=False)
            self.guard()
            self.seq = self.latest['system'][1]['last_rx_seq']
            self.business_id = self.args.first_action_id
            print('仅限空载，车轮落地、路径及机构全周无遮挡、充电器断开，人员可随时急停。')
            print('现有其他控制客户端须停止；本程序不清锁存、不自动复位。')
            require(input('准备就绪后输入 START（其他输入退出）：').strip() == 'START', '用户未开始')
            # input() pauses subscription callbacks. Drain/refresh all domains
            # before comparing their ages; checking after the first callback
            # would falsely reject the other domains retained before START.
            self.spin(1, checked=False)
            self.guard()
            self.armed = True
            if self.args.prepare_lift_home:
                self.event('preparation', name='顶升下端HOME；不计入六步演示')
                self.action('lift', 0, home=True)
            self.need_lift = True
            self.guard()
            require(limit_complete(self.latest['mechanism'][1], False), '底盘演示前顶升须在下限位')
            self.required_endpoint = False
            self.chassis('1 前进')
            self.chassis('2 后退', direction=-1)
            self.chassis('3 底盘原地逆时针一圈', turn=True)
            self.event('step_started', name='4 顶升上限位')
            self.required_endpoint = None
            self.action('lift', 72)
            self.required_endpoint = True
            self.event('step_completed', name='4 顶升上限位')
            self.event('step_started', name='5 托盘逆时针一圈')
            start = self.latest['mechanism'][1]['rotate_position_mrad']
            for target in tray_targets(start):
                self.action('rotate', target)
            check_tray_turn(start, self.latest['mechanism'][1]['rotate_position_mrad'])
            self.event('step_completed', name='5 托盘逆时针一圈')
            self.event('step_started', name='6 下降下限位')
            self.required_endpoint = None
            self.action('lift', 0)
            self.required_endpoint = False
            self.event('step_completed', name='6 下降下限位')
            self.guard()
            self.event('demo_completed')
        except (Exception, KeyboardInterrupt) as exc:
            self.event('demo_aborted', reason=str(exc) or type(exc).__name__)
            if self.armed:
                self.cleanup()
            raise
        finally:
            self.save()
            self.node.destroy_node()
            self.ros.shutdown()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--execute', action='store_true', help='实际ROS运行；仍须本地START')
    parser.add_argument('--dry-run', action='store_true', help='仅打印计划，不导入ROS')
    parser.add_argument('--distance-m', type=float, default=.5)
    parser.add_argument('--linear-m-s', type=float, default=.1)
    parser.add_argument('--angular-rad-s', type=float, default=.2)
    parser.add_argument('--lift-um-s', type=int, default=10000)
    parser.add_argument('--rotate-mdeg-s', type=int, default=30000)
    parser.add_argument('--prepare-lift-home', action='store_true', help='START后先顶升HOME准备')
    parser.add_argument('--first-action-id', type=int, default=10000,
                        help='必须大于当前会话已用编号；拒绝时不重试')
    parser.add_argument('--out', type=Path, help='新建JSON证据，执行时必填，不覆盖旧文件')
    args = parser.parse_args()
    cfg = DemoConfig(args.distance_m, args.linear_m_s, args.angular_rad_s,
                     args.lift_um_s, args.rotate_mdeg_s)
    cfg.validate()
    for n, step in enumerate(describe(cfg), 1):
        print(f'{n}. {step}')
    require(not (args.execute and args.dry_run), 'execute与dry-run不能同时使用')
    require(0 < args.first_action_id < 0xffffffff - 16, '初始动作编号超范围')
    if not args.execute:
        print('仅预览：未导入ROS，未发送任何指令。')
        return
    require(args.out is not None and not args.out.exists(), '执行须提供未存在的--out路径')
    args.out.parent.mkdir(parents=True, exist_ok=True)
    Demo(args, cfg).run()


if __name__ == '__main__':
    main()
