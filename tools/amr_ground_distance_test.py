#!/usr/bin/env python3
"""One supervised forward ground trial. Default is offline plan; no automatic retry.

Uses the existing velocity observer/zero flush. No mechanism commands, reset,
HOME, safety clearing, Agent restart or background repetition.
"""
import argparse
import json
import math
from pathlib import Path
import signal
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


class GroundRunner(Runner):
    def graph(self):
        nodes=self.node.get_node_names_and_namespaces()
        if nodes.count(('amr_drive','/'))!=1:
            raise TestAbort('amr_drive is not unique')
        ep={}
        for topic in ('/cmd_vel','/mechanism_cmd','/wheel/odom','/motion_cmd'):
            ep[topic]=dict(publishers=[x.node_name for x in self.node.get_publishers_info_by_topic(topic)],
                           subscribers=[x.node_name for x in self.node.get_subscriptions_info_by_topic(topic)])
        for topic in ('/cmd_vel','/mechanism_cmd'):
            if any(x!=self.name for x in ep[topic]['publishers']):
                raise TestAbort('Other motion publisher: '+topic+' '+str(ep[topic]['publishers']))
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
        self.pump(.5);self.graph();self.check();self.stopped()
        x0,y0,yaw0=pose(self.latest['odom']);c,s=math.cos(yaw0),math.sin(yaw0)
        baseline=self.latest['diag'];rejected=list(baseline.command_rejected_count)
        watchdog=baseline.watchdog_unhealthy_count
        start=last_send=last_graph=time.monotonic();last_send-=.1
        last_progress=0.;quiet=None;last_command=0.;peak=0.
        progress_at=start;progress_anchor=0.
        self.event('ground_trial_start',dict(goal_m=goal,peak_command_m_s=limit,origin=[x0,y0,yaw0],
            acceleration_command_m_s2=.6,deceleration_command_m_s2=.3,endpoint_reserve_m=.10))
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
                if quiet is not None:target=0.
                self.send(target);last_send=now;last_command=target
                self.event('ground_progress',dict(distance_m=progress,lateral_m=lateral,
                    heading_rad=heading,velocity_m_s=v,target_m_s=target))
            peak=max(peak,v);last_progress=progress
            if last_command==0 and progress>=goal-.15 and abs(v)<=.002 and abs(w)<=.01:
                quiet=now if quiet is None else quiet
                if now-quiet>=.7:
                    self.event('ground_trial_finished',dict(distance_m=progress,error_m=progress-goal,
                        peak_actual_m_s=peak,scope='odometry_only_not_external_distance_accuracy_acceptance'))
                    return
            elif quiet is not None:
                raise TestAbort('Motion after stop confirmation began')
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
