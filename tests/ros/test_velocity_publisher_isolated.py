#!/usr/bin/env python3
"""Run inside a network-isolated Humble container only; mock endpoints, never a vehicle."""
import json
import os
from pathlib import Path
import subprocess
import sys
import threading
import time

import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from amr_msgs.msg import FirmwareDiagnostics, MechanismState, SafetyState, BatteryState, MechanismCommand
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry


def case(name, script):
    rclpy.init()
    node = rclpy.create_node('amr_drive')
    qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.VOLATILE)
    pubs = {k:node.create_publisher(t, topic, qos) for k, t, topic in [
        ('diag',FirmwareDiagnostics,'/firmware_diagnostics'), ('mechanism',MechanismState,'/mechanism_state'),
        ('safety',SafetyState,'/safety_state'),('battery',BatteryState,'/battery_state'),('odom',Odometry,'/wheel/odom')]}
    state = dict(speed=0.0, first_motion=None, commands=[])
    def command(m):
        state['speed']=m.linear.x
        state['commands'].append(m.linear.x)
        if m.linear.x and state['first_motion'] is None:state['first_motion']=time.monotonic()
    subs = [node.create_subscription(Twist,'/cmd_vel',command,qos),
            node.create_subscription(MechanismCommand,'/mechanism_cmd',lambda m:None,qos)]
    extra = rclpy.create_node('amr_drive') if name=='duplicate' else None
    foreign = node.create_publisher(Twist,'/cmd_vel',qos) if name=='foreign_publisher' else None
    start = time.monotonic()
    def publish():
        now = time.monotonic()
        fault = state['first_motion'] is not None and now-state['first_motion']>.12
        d = FirmwareDiagnostics();d.uptime_ms=int((now-start)*1000)+1;d.interface_version=401
        d.build_id=0x12345678+(name=='wrong_build');pubs['diag'].publish(d)
        m=MechanismState();m.init_state=4;m.motion_allowed=True;m.time_synced=True
        m.lift_referenced=m.rotate_referenced=True;m.lift_position_valid=m.rotate_position_valid=True
        m.lift_velocity_valid=m.rotate_velocity_valid=True;m.lift_sample_age_ms=m.rotate_sample_age_ms=1
        pubs['mechanism'].publish(m)
        s=SafetyState();s.data_valid=True;s.estop_latched=True if name=='safety_fault' and fault else False;pubs['safety'].publish(s)
        b=BatteryState();b.data_valid=b.bms_online=True;b.sample_age_ms=1;pubs['battery'].publish(b)
        if not(name=='stale_odom' and fault):
            o=Odometry();o.header.frame_id='odom';o.child_frame_id='base_link';o.header.stamp=node.get_clock().now().to_msg()
            o.twist.twist.linear.x=state['speed'];pubs['odom'].publish(o)
    timer=node.create_timer(.02,publish)
    stop=threading.Event()
    def spin():
        while not stop.is_set():rclpy.spin_once(node,timeout_sec=.01)
    thread=threading.Thread(target=spin);thread.start()
    manifest=Path('/tmp/manifest-'+name+'.json');output=Path('/tmp/result-'+name+'.jsonl')
    manifest.write_text(json.dumps(dict(profile='raised-speed-test',chassis_limit_m_s=1.0,build_id='0x12345678')))
    try:
        args=[sys.executable,str(script),'--execute','--manifest',str(manifest),'--out',str(output)]
        if name!='normal_full':args+=['--speed','.02','--hold','.2']
        proc=subprocess.run(args,input='START\n'*6,text=True,capture_output=True,timeout=65)
        records=[json.loads(x) for x in output.read_text().splitlines()] if output.exists() else []
        commands=state['commands'];motion=[x for x in commands if x!=0]
        if name in ['normal','normal_full']:
            assert proc.returncode==0 and motion,(name,proc.stdout,proc.stderr)
            assert any(x['kind']=='step_result' for x in records)
            if name=='normal_full':
                assert [x['data']['speed_m_s'] for x in records if x['kind']=='step_result']==[.02,-.02,.5,-.5,1,-1]
                assert max(motion)==1 and min(motion)==-1
            else:assert abs(max(motion)-.02)<1e-8
        else:
            assert proc.returncode!=0,(name,proc.stdout,proc.stderr)
            assert not any(x['kind']=='step_result' for x in records)
            if name in ['duplicate','foreign_publisher','wrong_build']:assert not commands,(name,commands)
            else:assert motion and commands[-1]==0,(name,commands)
        print(json.dumps(dict(case=name,status='passed',returncode=proc.returncode,command_count=len(commands),
                              nonzero_count=len(motion),stdout=proc.stdout,stderr=proc.stderr)),flush=True)
    finally:
        stop.set();thread.join(2);node.destroy_node()
        if extra:extra.destroy_node()
        rclpy.shutdown()


if __name__=='__main__':
    assert os.environ.get('ROS_DOMAIN_ID')=='97','Requires isolated test domain 97'
    names=['normal_full'] if '--full-only' in sys.argv else ['normal','duplicate','foreign_publisher','wrong_build','stale_odom','safety_fault','normal_full']
    for name in names:
        case(name, Path(__file__).resolve().parent/'amr_velocity_test.py')
