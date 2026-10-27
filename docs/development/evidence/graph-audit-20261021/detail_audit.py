from pathlib import Path
import getpass,json,shlex
import paramiko
fw=Path(__file__).resolve().parents[2];out=Path(__file__).resolve().parent
c=paramiko.SSHClient();c.load_host_keys(str(fw/'build/rk-inspection-20261021/known_hosts'));c.set_missing_host_key_policy(paramiko.RejectPolicy())
p=getpass.getpass('RK SSH password (not stored): ');c.connect('192.168.58.2',username='neardi',password=p,timeout=10,allow_agent=False,look_for_keys=False);del p
d={}
def run(k,cmd):
 i,o,e=c.exec_command(cmd,timeout=50);v=o.read().decode('utf-8','replace');err=e.read().decode('utf-8','replace');rc=o.channel.recv_exit_status();d[k]={'command':cmd,'stdout':v,'stderr':err,'rc':rc};print(k,rc,v[:1500],err[:1000],flush=True);(out/'details-final.json').write_text(json.dumps(d,ensure_ascii=False,indent=2)+'\n',encoding='utf-8')
def base(k,cmd):run(k,'docker exec ros2_humble_arm64 /bin/bash --noprofile --norc -c '+shlex.quote(cmd))
try:
 run('agent_sessions',"docker logs ros2_humble_arm64 2>&1 | grep -E 'Root.cpp.*(create_client|delete_client)|establish_session|create_participant' | tail -50")
 base('inertial_launch',"cat /amr_ws/chassis_ws/install/fdilink_ahrs/share/fdilink_ahrs/launch/ahrs_driver.launch.py; cat /tmp/launch_params_xfb26zqh; find /amr_ws/chassis_ws -maxdepth 3 -type d -name '*ahrs*'")
 base('base_launch',"cat /amr_ws/chassis_ws/install/chassis_bringup/share/chassis_bringup/launch/xhbot_amr_launch.py")
 base('inertial_sources',"find /amr_ws -type f \\( -name '*ahrs*.cpp' -o -name '*ahrs*.h' \\) 2>/dev/null | head -30; strings /amr_ws/chassis_ws/install/fdilink_ahrs/lib/fdilink_ahrs/ahrs_driver_node | grep -E 'NED|Odometry|odom|INSGPS|insgps|body_speed|ned' | head -65")
 graph='''import rclpy,json,time
from rclpy.node import Node
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
rclpy.init();n=Node('graph_endpoint_liveness_audit');cnt={};last={}
def cb(t,m,info):
 g=bytes(info.publisher_gid).hex();key=t+' '+g;cnt[key]=cnt.get(key,0)+1
 last[key]=dict(frame=m.header.frame_id,child=m.child_frame_id,sec=m.header.stamp.sec,ns=m.header.stamp.nanosec)
def callback(t):
 def f(m,i):cb(t,m,i)
 return f
s=[n.create_subscription(Odometry,t,callback(t),qos_profile_sensor_data) for t in ['/NED_odometry','/wheel/odom']]
end=time.monotonic()+12
while time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.2)
print(json.dumps(dict(counts=cnt,last=last,nodes=n.get_node_names_and_namespaces()),indent=2));n.destroy_node();rclpy.shutdown()
'''
 run('live_writer_counts','docker exec amr_debug /bin/bash -c '+shlex.quote('python3 -c '+shlex.quote(graph)))
finally:c.close()
