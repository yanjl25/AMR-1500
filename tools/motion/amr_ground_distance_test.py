#!/usr/bin/env python3
"""One supervised forward ground trial. Default is offline plan; no automatic retry.

Uses the existing velocity observer/zero flush. No mechanism commands, reset,
HOME, safety clearing, Agent restart or background repetition.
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
import os
import subprocess
import time
from amr_velocity_test import Runner, TestAbort


def speed_target(distance, actual, elapsed, limit=1.0, goal=8.0):
    if not all(math.isfinite(x) for x in (distance, actual, elapsed, limit, goal)):
        raise TestAbort('nonfinite motion input')
    # Experimental command slopes, not a certified physical braking envelope.
    # Reserve 0.10m, including 100ms command publication travel at peak speed.
    remaining = goal - distance - .10
    if remaining <= 0:
        return 0.0
    return min(limit, max(0.0, elapsed)*.6, math.sqrt(2*.3*remaining))


def pose(odom):
    p, q = odom.pose.pose.position, odom.pose.pose.orientation
    values = (p.x,p.y,q.x,q.y,q.z,q.w)
    if not all(math.isfinite(x) for x in values):
        raise TestAbort('nonfinite odometry pose')
    if abs(sum(x*x for x in (q.x,q.y,q.z,q.w))-1)>.02:
        raise TestAbort('invalid odometry quaternion')
    return p.x,p.y,math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))


class CommandSourceGuard:
    """Observe DDS source identity; never exempts zero or equal-value commands."""
    def __init__(self):
        self.own_gid=None
        self.own_mechanism_gid=None

    def accept(self, topic, gid):
        gid=bytes(gid)
        own=self.own_gid if topic=='/cmd_vel' else self.own_mechanism_gid if topic=='/mechanism_cmd' else None
        return bool(gid and any(gid) and own is not None and gid==own)


class StopConfirmation:
    def __init__(self):
        self.latched_at=None
        self.quiet_since=None

    def update(self,terminal_zero,stopped,now):
        if terminal_zero and self.latched_at is None:self.latched_at=now
        if self.latched_at is None:return False
        if stopped:
            if self.quiet_since is None:self.quiet_since=now
        else:self.quiet_since=None
        if now-self.latched_at>3 and self.quiet_since is None:
            raise TestAbort('Terminal zero not followed by stable stop')
        return self.quiet_since is not None and now-self.quiet_since>=.7


class GroundRunner(Runner):
    def configure_axes(self):pass
    def begin_distance(self):pass
    def terminal_axes_ready(self):return True
    def poll_sources(self):
        proc=getattr(self,'source_process',None)
        if proc is None:return
        if proc.poll() is not None:raise TestAbort('Source observer exited')
        try:
            data=os.read(proc.stdout.fileno(),65536)
        except BlockingIOError:data=b''
        self.source_buffer+=data
        while b'\n' in self.source_buffer:
            line,self.source_buffer=self.source_buffer.split(b'\n',1)
            record=json.loads(line)
            if record['kind']=='heartbeat':
                self.source_beat=record['monotonic_ns']/1e9
            elif record['kind']=='command':
                self.event('observed_command_source',record)
                if not self.source_guard.accept(record['topic'],bytes.fromhex(record['gid'])):
                    raise TestAbort('Foreign/unknown command source: '+record['topic'])
            else:raise TestAbort('Unknown source observer record')
        now=time.monotonic()
        if self.source_beat is None:
            if now-self.source_started>5:raise TestAbort('Source observer never became ready')
        elif not 0<=now-self.source_beat<.5:
            raise TestAbort('Source observer heartbeat stale/invalid')

    def pump(self,seconds):
        end=time.monotonic()+seconds
        while time.monotonic()<end:
            self.poll_sources()
            super().pump(min(.02,max(0,end-time.monotonic())))
            self.poll_sources()

    def close(self,flush_zero=True):
        try:super().close(flush_zero)
        finally:
            proc=getattr(self,'source_process',None)
            if proc is not None:
                if proc.poll() is None:
                    proc.terminate()
                    try:proc.wait(timeout=3)
                    except subprocess.TimeoutExpired:proc.kill();proc.wait(timeout=3)
                proc.stdout.close()

    def discover(self):
        self.source_guard=CommandSourceGuard()
        super().discover()
        # Old Humble rclpy discards MessageInfo; use bounded, publisher-free
        # rclcpp observer. DDS observation still is not a hardware interlock.
        binary=_AMR_TOOLS_DIR/'command-source-20261106/build/amr_command_source_observer'
        if not binary.is_file():raise TestAbort('Compiled source observer missing')
        self.source_process=subprocess.Popen([str(binary)],stdout=subprocess.PIPE)
        os.set_blocking(self.source_process.stdout.fileno(),False)
        self.source_buffer=b'';self.source_beat=None;self.source_started=time.monotonic()
        self.event('silence_observation_started',dict(seconds=5))
        self.pump(5.)
        if self.source_beat is None:raise TestAbort('Missing source heartbeat')
        self.check();self.graph()
        self.event('silence_observation_passed',dict(seconds=5))

    def graph(self):
        nodes=self.node.get_node_names_and_namespaces()
        if nodes.count(('amr_drive','/'))!=1:
            raise TestAbort('amr_drive is not unique')
        ep={}
        for topic in ('/cmd_vel','/mechanism_cmd','/wheel/odom','/motion_cmd'):
            ep[topic]=dict(publishers=[x.node_name for x in self.node.get_publishers_info_by_topic(topic)],
                           subscribers=[x.node_name for x in self.node.get_subscriptions_info_by_topic(topic)])
        for topic in ('/cmd_vel','/mechanism_cmd'):
            if ep[topic]['subscribers'].count('amr_drive')!=1:
                raise TestAbort('Missing/duplicate MCU motion subscriber')
        if ep['/wheel/odom']['publishers']!=['amr_drive'] or 'amr_drive' in ep['/motion_cmd']['subscribers']:
            raise TestAbort('Unexpected odometry or legacy motion endpoint')
        self.event('graph',ep)
        return ep

    def run_distance(self, goal, limit):
        self.discover()
        if abs(self.latest['odom'].twist.twist.linear.x)>.002 or abs(self.latest['odom'].twist.twist.angular.z)>.01:
            raise TestAbort('Vehicle not initially stationary')
        self.pub=self.node.create_publisher(self.Twist,'/cmd_vel',self.qos)
        own=[x for x in self.node.get_publishers_info_by_topic('/cmd_vel') if x.node_name==self.name]
        if len(own)!=1 or not any(own[0].endpoint_gid):
            raise TestAbort('Cannot establish own publisher GID before sending')
        self.source_guard.own_gid=bytes(own[0].endpoint_gid)
        self.event('own_publisher_identity',dict(gid=self.source_guard.own_gid.hex()))
        self.configure_axes()
        self.pump(.5);self.graph();self.check();self.stopped()
        x0,y0,yaw0=pose(self.latest['odom']);c,s=math.cos(yaw0),math.sin(yaw0)
        baseline=self.latest['diag'];rejected=list(baseline.command_rejected_count)
        watchdog=baseline.watchdog_unhealthy_count
        start=last_send=last_graph=time.monotonic();last_send-=.1
        last_progress=0.;last_command=0.;peak=0.;stop=StopConfirmation()
        progress_at=start;progress_anchor=0.
        self.event('ground_trial_start',dict(goal_m=goal,peak_command_m_s=limit,origin=[x0,y0,yaw0],
            acceleration_command_m_s2=.6,deceleration_command_m_s2=.3,endpoint_reserve_m=.10))
        self.begin_distance()
        while True:
            now=time.monotonic();self.check()
            if now-start>40 or now-last_send>.25:
                raise TestAbort('Trial timeout or publication scheduling gap')
            o=self.latest['odom'];x,y,yaw=pose(o)
            progress=(x-x0)*c+(y-y0)*s;lateral=-(x-x0)*s+(y-y0)*c
            heading=math.atan2(math.sin(yaw-yaw0),math.cos(yaw-yaw0))
            v=o.twist.twist.linear.x;w=o.twist.twist.angular.z
            if not math.isfinite(v) or not math.isfinite(w):raise TestAbort('nonfinite velocity')
            if progress>progress_anchor+.01:progress_anchor=progress;progress_at=now
            if last_command>.05 and now-progress_at>2.:
                raise TestAbort('No forward odometry progress despite command')
            if progress<-.03 or progress>goal+.15 or abs(progress-last_progress)>.25:
                raise TestAbort('Wrong direction, overshoot or odometry discontinuity')
            if abs(lateral)>.15 or abs(heading)>.12 or abs(w)>.15 or v<-.02 or v>limit+.15:
                raise TestAbort('Ground trajectory/velocity outside experiment envelope')
            d=self.latest['diag']
            if list(d.command_rejected_count)!=rejected or d.watchdog_unhealthy_count!=watchdog:
                raise TestAbort('Command rejected or new watchdog unhealthy report')
            target=speed_target(progress,v,now-start,limit,goal)
            if now-last_send>=.095:
                # Do not allow position noise to restart after terminal zero.
                if stop.latched_at is not None:target=0.
                self.send(target);last_send=now;last_command=target
                self.event('ground_progress',dict(distance_m=progress,lateral_m=lateral,
                    heading_rad=heading,velocity_m_s=v,target_m_s=target))
            peak=max(peak,v);last_progress=progress
            stable=stop.update(last_command==0 and progress>=goal-.15,
                               abs(v)<=.002 and abs(w)<=.01,now)
            if stable and self.terminal_axes_ready():
                self.event('ground_trial_finished',dict(distance_m=progress,error_m=progress-goal,
                    peak_actual_m_s=peak,scope='odometry_only_not_external_distance_accuracy_acceptance'))
                return
            if now-last_graph>=.5:self.graph();last_graph=now
            self.pump(.01)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    mode=p.add_mutually_exclusive_group()
    mode.add_argument('--execute',action='store_true')
    mode.add_argument('--preflight',action='store_true',help='read-only graph/state check; no publisher')
    p.add_argument('--build-id',type=lambda x:int(x,0),default=0xc24a51ad)
    p.add_argument('--out',type=Path);a=p.parse_args()
    if not a.execute and not a.preflight:
        print(json.dumps(dict(plan_only=True,peak_m_s=1,distance_m=8,includes_acceleration_and_stop=True,
            command_acceleration_m_s2=.6,command_deceleration_m_s2=.3,
            reserve_m=.10,requires='exclusive motion publishers and supervised clear ground path')));return 0
    if a.out is None or a.out.exists():p.error('new --out required')
    def terminate(*_):raise KeyboardInterrupt('operator stop')
    signal.signal(signal.SIGTERM,terminate);signal.signal(signal.SIGINT,terminate)
    r=None
    try:
        r=GroundRunner(dict(build_id=hex(a.build_id),profile='supervised-ground-distance'),a.out)
        if a.preflight:
            r.discover();r.event('preflight_passed',dict(motion_publisher_created=False));return 0
        r.run_distance(8.,1.);return 0
    except (Exception,KeyboardInterrupt) as exc:
        if r:r.event('abort',dict(reason=str(exc)))
        print('Stopped; no retry: '+str(exc),flush=True);return 2
    finally:
        if r:r.close()


if __name__=='__main__':raise SystemExit(main())
