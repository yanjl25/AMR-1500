#!/usr/bin/env python3
"""Wheels-raised RX silence experiment. Reuses gates; normal silence has NO zero command.

Any abnormal condition invokes a separately logged rescue zero and invalidates
the experiment. Diagnostic 1Hz proves timeout state, not precise 300ms timing.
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
import signal
import time
from amr_velocity_test import Runner, TestAbort, plan


class TimeoutRunner(Runner):
    def send(self, speed):
        super().send(speed)
        self.last_transmit = time.monotonic()

    def step(self, item):
        self.pump(1.2)
        self.graph()
        self.check()
        if abs(self.latest['odom'].twist.twist.linear.x) > .002:
            raise TestAbort('开始前底盘未静止')
        if self.pub is None:
            self.pub = self.node.create_publisher(self.Twist, '/cmd_vel', self.qos)
            self.pump(.5)
            self.graph()
        self.event('setup_zero_phase', item)
        self.stopped()
        baseline = list(self.latest['diag'].command_rejected_count)
        clamped = list(self.latest['diag'].command_clamped_count)
        started = last_send = next_graph = time.monotonic()
        last_send -= .1
        hold_at = None
        completed = False
        motion_seen = False
        try:
            while hold_at is None or time.monotonic()-hold_at < item['hold_s']:
                now = time.monotonic()
                self.check()
                if now-started > item['ramp_s']+item['hold_s']+.5 or now-last_send > .25:
                    raise TestAbort('发布调度中断或步骤超过时限')
                actual = self.latest['odom'].twist.twist.linear.x
                motion_seen = motion_seen or actual*math.copysign(1,item['speed_m_s']) >= min(.005,abs(item['speed_m_s'])/2)
                if actual*math.copysign(1,item['speed_m_s']) < -.002:
                    raise TestAbort('实际方向相反')
                if now-last_send >= .095:
                    speed = math.copysign(min(abs(item['speed_m_s']),(now-started)*.6),item['speed_m_s'])
                    self.send(speed)
                    last_send = now
                    if abs(speed)==abs(item['speed_m_s']) and hold_at is None:
                        hold_at=now
                        self.event('timeout_hold_started',item)
                self.pump(.01)
                if now >= next_graph:
                    self.graph();next_graph=now+1
            # This is deliberately a publication gap; do not call stopped()/send(0).
            cut = time.monotonic()
            if not motion_seen:
                raise TestAbort('没有实际运动证据，不能把静止超时算作停车验证')
            last_nonzero = self.last_transmit
            self.event('publication_stopped',dict(**item,last_nonzero_sent_at=last_nonzero))
            quiet = None
            diag_at = None
            witnesses = []
            while time.monotonic()-cut < 5:
                self.pump(.01)
                self.check()
                now = time.monotonic()
                d = self.latest['diag']
                if list(d.command_rejected_count)!=baseline or list(d.command_clamped_count)!=clamped:
                    raise TestAbort('拒绝/限幅计数增长，本次停发实验无效')
                if abs(self.latest['odom'].twist.twist.linear.x) <= .002:
                    quiet = now if quiet is None else quiet
                else:
                    quiet = None
                if self.received['diag'] != diag_at:
                    diag_at=self.received['diag']
                    if d.command_timeout_bits&1 and d.command_age_ms[0]>=300:
                        witnesses.append(dict(at=diag_at,rx=[int(v) for v in d.command_rx_count],age_ms=[int(v) for v in d.command_age_ms]))
                if now >= next_graph:
                    self.graph();next_graph=now+1
                if len(witnesses)>=2 and witnesses[-1]['rx']==witnesses[-2]['rx'] and quiet is not None and now-quiet>=.5:
                    # Also require actual prior movement, not a motionless synthetic timeout.
                    values=[w['rx'][0] for w in witnesses]
                    if values[-1] <= 0:raise TestAbort('无命令受理证据')
                    result=dict(**item,publication_stopped_at=cut,last_nonzero_sent_at=last_nonzero,
                                diagnostic_timeout_witnesses=witnesses,
                                near_zero_observed_after_last_send_s=quiet-last_nonzero,
                                stop_confirmed_after_last_send_s=now-last_nonzero,
                                status='silence_stop_observed_precise_timing_requires_SWD',
                                zero_sent_in_observation=False)
                    self.event('timeout_step_result',result)
                    print(json.dumps(result,ensure_ascii=False),flush=True)
                    completed=True
                    return
            raise TestAbort('停发5秒内未同时取得停稳和接收超时证据')
        finally:
            if not completed:
                self.event('rescue_zero',dict(reason='异常兜底；此段不能算纯停发通过'))
                self.send(0)


def main(argv=None):
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--execute',action='store_true')
    p.add_argument('--manifest',type=Path)
    p.add_argument('--out',type=Path)
    p.add_argument('--speed',type=float)
    p.add_argument('--hold',type=float,default=2)
    a=p.parse_args(argv)
    try:
        steps=plan(a.speed,a.hold)
    except ValueError as e:
        p.error(str(e))
    if not a.execute:
        print(json.dumps(dict(mode='silence_plan_only_no_ROS',steps=steps),ensure_ascii=False,indent=2));return 0
    if not a.manifest or not a.out:p.error('需要配套manifest和新日志路径')
    m=json.loads(a.manifest.read_text(encoding='utf-8'))
    if m.get('profile')!='raised-speed-test' or m.get('chassis_limit_m_s')!=1.0 or not 0<int(m['build_id'],0)<=0xffffffff:p.error('不是匹配的架空验证清单')
    def terminate(*_):raise KeyboardInterrupt('终止信号')
    signal.signal(signal.SIGTERM,terminate)
    r=None;success=False
    try:
        r=TimeoutRunner(m,a.out);r.discover()
        for i,item in enumerate(steps,1):
            print(f'停发实验{i}/{len(steps)}：{item["speed_m_s"]:+g}m/s，保持{item["hold_s"]}秒后停止发布，不补零速。',flush=True)
            if input('确认架空固定且可急停；仅输入START执行本段：').strip()!='START':raise TestAbort('操作者终止')
            r.step(item)
        r.event('timeout_result',dict(status='completed_silence_observations',precise_300ms_timing='requires_SWD'))
        success=True;return 0
    except (Exception,KeyboardInterrupt) as e:
        if r:r.event('abort',dict(reason=str(e)))
        print('中止，不自动重试：'+str(e),flush=True);return 2
    finally:
        if r:r.close(flush_zero=not success)


if __name__=='__main__':raise SystemExit(main())
