import math
import sys
import unittest
import json
import os
import time
from types import SimpleNamespace
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
from amr_ground_distance_test import speed_target,TestAbort,CommandSourceGuard,GroundRunner,StopConfirmation
from amr_ground_combined_test import rotation_speed


class PlanTest(unittest.TestCase):
    def test_terminal_zero_remains_latched_through_stop_settling(self):
        s=StopConfirmation()
        self.assertFalse(s.update(False,True,0))
        self.assertIsNone(s.latched_at)
        self.assertFalse(s.update(True,False,1))
        self.assertFalse(s.update(False,True,1.1))
        self.assertFalse(s.update(False,False,1.2)) # recorded zero->-0.014m/s transition
        self.assertEqual(s.latched_at,1)
        self.assertFalse(s.update(False,True,1.3))
        self.assertFalse(s.update(False,True,1.9))
        self.assertTrue(s.update(False,True,2.1))
        s=StopConfirmation();s.update(True,False,0)
        with self.assertRaises(TestAbort):s.update(False,False,3.1)
    def test_combined_rotation_absolute_target_and_limits(self):
        for lag in (.02,.1,.2):
            angle=math.radians(1.7);velocity=command=peak=0.
            for n in range(1500):
                if n%10==0:command=rotation_speed(angle,n*.01)
                velocity+=(command-velocity)*min(.01/lag,1)
                angle+=velocity*.01;peak=max(peak,velocity)
            self.assertLessEqual(peak,math.radians(10)+1e-9)
            self.assertLess(abs(angle-math.pi/2),math.radians(.5))
        self.assertEqual(rotation_speed(math.pi/2,10),0)
        with self.assertRaises(TestAbort):rotation_speed(math.radians(93),10)
        with self.assertRaises(TestAbort):rotation_speed(math.nan,10)

    def test_observer_pipe_liveness_and_foreign_source(self):
        read,write=os.pipe();os.set_blocking(read,False)
        stream=os.fdopen(read,'rb',buffering=0)
        r=GroundRunner.__new__(GroundRunner)
        r.source_process=SimpleNamespace(poll=lambda:None,stdout=stream)
        r.source_guard=CommandSourceGuard();r.source_guard.own_gid=bytes([1])*24
        r.source_buffer=b'';r.source_beat=None;r.source_started=time.monotonic()
        r.event=lambda *args:None
        def send(x):os.write(write,(json.dumps(x)+'\n').encode())
        try:
            send(dict(kind='heartbeat',monotonic_ns=time.monotonic_ns()))
            send(dict(kind='command',topic='/cmd_vel',gid=r.source_guard.own_gid.hex()))
            r.poll_sources()
            send(dict(kind='command',topic='/cmd_vel',gid=(bytes([2])*24).hex()))
            with self.assertRaises(TestAbort):r.poll_sources()
            r.source_beat=time.monotonic()-1
            with self.assertRaises(TestAbort):r.poll_sources()
            r.source_process.poll=lambda:0
            with self.assertRaises(TestAbort):r.poll_sources()
        finally:stream.close();os.close(write)
    def test_sources_before_and_after_ownership(self):
        g=CommandSourceGuard();own=bytes([1])*24;foreign=bytes([2])*24
        self.assertFalse(g.accept('/cmd_vel',own))
        self.assertFalse(g.accept('/mechanism_cmd',own))
        g.own_gid=own
        self.assertTrue(g.accept('/cmd_vel',own))
        for topic in ['/cmd_vel','/mechanism_cmd']:
            self.assertFalse(g.accept(topic,foreign))
            self.assertFalse(g.accept(topic,b''))
            self.assertFalse(g.accept(topic,bytes(24)))
        self.assertFalse(g.accept('/mechanism_cmd',own))
        g.own_mechanism_gid=foreign
        self.assertTrue(g.accept('/mechanism_cmd',foreign))
        self.assertFalse(g.accept('/cmd_vel',foreign))
    def test_reject_nonfinite_and_terminal_zero(self):
        for value in (math.nan,math.inf,-math.inf):
            with self.assertRaises(TestAbort):speed_target(value,0,0)
        for distance in (7.9,8,8.1):self.assertEqual(speed_target(distance,1,10),0)

    def test_lagged_plant_reaches_peak_then_stops(self):
        # Independent first-order plant at 10ms; commands held 100ms.
        # Checks experiment profile, not real stopping performance or ROS.
        for lag in (.02,.1,.2):
            x=v=command=peak=0.
            for n in range(4000):
                t=n*.01
                if n%10==0:command=speed_target(x,v,t)
                self.assertTrue(0<=command<=1)
                v+=(command-v)*min(.01/lag,1);x+=v*.01;peak=max(peak,v)
                if x>=7.85 and command==0 and v<.002:break
            else:self.fail('profile never stopped')
            self.assertGreater(peak,.98)
            self.assertTrue(7.85<=x<=8.15,(lag,x))


if __name__=='__main__':unittest.main()
