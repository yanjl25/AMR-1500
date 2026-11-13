#!/usr/bin/env python3
"""Supervised 8m forward trial with +10deg/s tray rotation to absolute 90deg.

Default plan-only. No lift, HOME, reset, Agent or business control. No retry.
Rotation tolerances below are experimental stop/abort criteria, not product
accuracy acceptance. Public angle is periodic; reject starts outside 0..85deg.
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
from amr_ground_distance_test import GroundRunner,TestAbort
from amr_velocity_test import require_states


def rotation_speed(angle,elapsed):
    if not math.isfinite(angle) or not math.isfinite(elapsed):raise TestAbort('Nonfinite rotation')
    error=math.pi/2-angle
    if error < -math.radians(2):raise TestAbort('Tray overshot absolute target by >2deg')
    if error<=math.radians(.2):return 0.
    return min(math.radians(10),max(0.,elapsed)*math.radians(30),
               2*max(0.,error-math.radians(.1)),
               math.sqrt(2*math.radians(30)*max(0.,error-math.radians(.1))))


class CombinedRunner(GroundRunner):
    def check(self):
        if self.bad:raise TestAbort(self.bad)
        require_states(self.latest,self.received,time.monotonic(),self.build_id,
                       allowed_rotate_speed=math.radians(10))
        m=self.latest['mechanism']
        if not m.lift_position_valid or not m.rotate_position_valid:
            raise TestAbort('Mechanism position/reference invalid')

    def configure_axes(self):
        from amr_msgs.msg import MechanismCommand
        self.MechanismCommand=MechanismCommand;self.axis_active=False;self.arrived_at=None
        m=self.latest['mechanism']
        if abs(m.rotate_velocity)>.02 or abs(m.lift_velocity)>.002:
            raise TestAbort('Axes not initially stationary')
        if not 0<=m.rotate_angle<=math.radians(85):
            raise TestAbort('Need trusted starting angle 0..85deg; will not reposition automatically')
        self.axis_pub=self.node.create_publisher(MechanismCommand,'/mechanism_cmd',self.qos)
        own=[x for x in self.node.get_publishers_info_by_topic('/mechanism_cmd') if x.node_name==self.name]
        if len(own)!=1 or not any(own[0].endpoint_gid):raise TestAbort('Cannot establish own axis GID')
        self.source_guard.own_mechanism_gid=bytes(own[0].endpoint_gid)
        self.event('own_axis_publisher_identity',dict(gid=self.source_guard.own_mechanism_gid.hex()))

    def begin_distance(self):
        self.axis_started=time.monotonic();self.axis_active=True
        self.event('rotation_start',dict(angle_rad=self.latest['mechanism'].rotate_angle,
            absolute_target_rad=math.pi/2,peak_rad_s=math.radians(10),stop_band_deg=.5,overshoot_abort_deg=2))

    def send(self,speed):
        super().send(speed)
        if not hasattr(self,'axis_pub'):return
        now=time.monotonic();msg=self.MechanismCommand()
        if self.axis_active:
            m=self.latest['mechanism']
            msg.rotate_velocity=rotation_speed(m.rotate_angle,now-self.axis_started)
            if msg.rotate_velocity==0 and abs(m.rotate_angle-math.pi/2)<=math.radians(.5) and abs(m.rotate_velocity)<=.02:
                self.arrived_at=now if self.arrived_at is None else self.arrived_at
            else:self.arrived_at=None
        self.axis_pub.publish(msg)
        self.event('mechanism_command',dict(lift_velocity=0.,rotate_velocity=msg.rotate_velocity))

    def terminal_axes_ready(self):
        return self.arrived_at is not None and time.monotonic()-self.arrived_at>=.5

    def close(self,flush_zero=True):
        self.axis_active=False
        super().close(flush_zero)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    mode=p.add_mutually_exclusive_group();mode.add_argument('--execute',action='store_true');mode.add_argument('--preflight',action='store_true')
    p.add_argument('--out',type=Path);a=p.parse_args()
    if not a.execute and not a.preflight:
        print(json.dumps(dict(plan_only=True,peak_m_s=1,distance_m=8,tray_deg_s=10,
             tray_absolute_target_deg=90,no_automatic_repositioning=True)));return 0
    if a.out is None or a.out.exists():p.error('New --out required')
    def stop(*_):raise KeyboardInterrupt('Operator stop')
    signal.signal(signal.SIGINT,stop);signal.signal(signal.SIGTERM,stop)
    r=None
    try:
        r=CombinedRunner(dict(build_id='0xc24a51ad',profile='supervised-ground-combined'),a.out)
        if a.preflight:
            r.discover();m=r.latest['mechanism']
            if not 0<=m.rotate_angle<=math.radians(85) or abs(m.rotate_velocity)>.02:
                raise TestAbort('Unsuitable tray starting angle/velocity')
            r.event('combined_preflight_passed',dict(angle_rad=m.rotate_angle,no_publisher=True));return 0
        r.run_distance(8.,1.);return 0
    except (Exception,KeyboardInterrupt) as exc:
        if r:r.event('abort',dict(reason=str(exc)))
        print('Stopped; no retry: '+str(exc),flush=True);return 2
    finally:
        if r:r.close()


if __name__=='__main__':raise SystemExit(main())
