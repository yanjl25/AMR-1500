"""Isolated domain97 mock: success must have NO cleanup zero; failure must rescue."""
import json,os,subprocess,sys,threading,time
from pathlib import Path
import rclpy
from rclpy.qos import QoSProfile,ReliabilityPolicy,DurabilityPolicy
from amr_msgs.msg import FirmwareDiagnostics,MechanismState,SafetyState,BatteryState,MechanismCommand
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry


def case(name):
    rclpy.init();n=rclpy.create_node('amr_drive');q=QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT,durability=DurabilityPolicy.VOLATILE)
    pubs={k:n.create_publisher(t,topic,q) for k,t,topic in [('d',FirmwareDiagnostics,'/firmware_diagnostics'),('m',MechanismState,'/mechanism_state'),('s',SafetyState,'/safety_state'),('b',BatteryState,'/battery_state'),('o',Odometry,'/wheel/odom')]}
    state=dict(value=0.0,at=None,rx=0,commands=[])
    def command(m):state.update(value=m.linear.x,at=time.monotonic(),rx=state['rx']+1);state['commands'].append((time.monotonic(),m.linear.x))
    subs=[n.create_subscription(Twist,'/cmd_vel',command,q),n.create_subscription(MechanismCommand,'/mechanism_cmd',lambda m:None,q)]
    start=time.monotonic()
    def publish():
        now=time.monotonic();age=now-state['at'] if state['at'] else 999
        expired=age>=.3 and state['rx']>0 and name!='timeout_disabled'
        d=FirmwareDiagnostics();d.interface_version=401;d.build_id=0x12345678;d.uptime_ms=int((now-start)*1000)+1
        d.command_age_ms=[int(age*1000),4294967295];d.command_timeout_bits=1 if expired else 0
        if name=='foreign_refresh' and expired:state['rx']+=1
        d.command_rx_count=[state['rx'],0];pubs['d'].publish(d)
        m=MechanismState();m.init_state=4;m.motion_allowed=True;m.lift_referenced=m.rotate_referenced=True
        m.lift_velocity_valid=m.rotate_velocity_valid=True;m.lift_sample_age_ms=m.rotate_sample_age_ms=1;pubs['m'].publish(m)
        s=SafetyState();s.data_valid=True;s.estop_latched=True if name=='safety_fault' and state['value'] and age>.15 else False;pubs['s'].publish(s)
        b=BatteryState();b.data_valid=b.bms_online=True;b.sample_age_ms=1;pubs['b'].publish(b)
        if not(name=='stale_odom' and state['value'] and age>.15):
            o=Odometry();o.header.frame_id='odom';o.child_frame_id='base_link';o.header.stamp=n.get_clock().now().to_msg();o.twist.twist.linear.x=0.0 if expired else state['value'];pubs['o'].publish(o)
    timer=n.create_timer(.02,publish);stop=threading.Event()
    def spin():
        while not stop.is_set():rclpy.spin_once(n,timeout_sec=.01)
    th=threading.Thread(target=spin);th.start()
    mfile=Path('/tmp/manifest-'+name+'.json');mfile.write_text(json.dumps(dict(profile='raised-speed-test',chassis_limit_m_s=1,build_id='0x12345678')))
    logfile=Path('/tmp/timeout-'+name+'.jsonl')
    try:
        proc=subprocess.run([sys.executable,'/case/amr_rx_timeout_test.py','--execute','--manifest',str(mfile),'--out',str(logfile),'--speed','-.02' if name=='normal_reverse' else '.02','--hold','.2'],input='START\n',text=True,capture_output=True,timeout=18)
        rows=[json.loads(x) for x in logfile.read_text().splitlines()];cuts=[x for x in rows if x['kind']=='publication_stopped'];results=[x for x in rows if x['kind']=='timeout_step_result']
        if name.startswith('normal'):
            assert proc.returncode==0 and len(results)==len(cuts)==1,(name,proc.stdout,proc.stderr)
            assert not any(x['kind'] in ['rescue_zero','abort'] for x in rows)
            assert not any(x['kind']=='command' for x in rows if x['monotonic_s']>=cuts[0]['monotonic_s']), 'published during/after successful silence'
            assert state['commands'][-1][1]!=0
        else:
            assert proc.returncode!=0 and not results,(name,proc.stdout,proc.stderr)
            assert any(x['kind']=='rescue_zero' for x in rows) and state['commands'][-1][1]==0
        print(json.dumps(dict(case=name,status='passed',rc=proc.returncode,stdout=proc.stdout,stderr=proc.stderr)),flush=True)
    finally:stop.set();th.join(2);n.destroy_node();rclpy.shutdown()


if __name__=='__main__':
    assert os.environ.get('ROS_DOMAIN_ID')=='97'
    for name in ['normal_forward','normal_reverse','timeout_disabled','foreign_refresh','stale_odom','safety_fault']:case(name)
