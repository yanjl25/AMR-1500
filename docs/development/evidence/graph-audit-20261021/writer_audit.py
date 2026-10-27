import getpass,json,shlex
from pathlib import Path
import paramiko
fw=Path(__file__).resolve().parents[2];out=Path(__file__).resolve().parent
c=paramiko.SSHClient();c.load_host_keys(str(fw/'build/rk-inspection-20261021/known_hosts'));c.set_missing_host_key_policy(paramiko.RejectPolicy())
p=getpass.getpass('RK SSH password (not stored): ');c.connect('192.168.58.2',username='neardi',password=p,timeout=10,allow_agent=False,look_for_keys=False);del p
code='''import rclpy,json,time
from rclpy.node import Node
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
rclpy.init();n=Node('odometry_writer_audit');counts={};info={};last={};errors=[]
topics=['/NED_odometry','/wheel/odom']
subs={t:n.create_subscription(Odometry,t,lambda m:None,qos_profile_sensor_data) for t in topics}
end=time.monotonic()+12
while time.monotonic()<end:
 for t,s in subs.items():
  with s.handle:
   data=s.handle.take_message(Odometry,False)
  if data:
   m,i=data
   info[t]=repr(i)
   gid=i.get('publisher_gid',None) if isinstance(i,dict) else None
   k=t+' '+str(gid);counts[k]=counts.get(k,0)+1
   last[k]=dict(frame=m.header.frame_id,child=m.child_frame_id,sec=m.header.stamp.sec,ns=m.header.stamp.nanosec)
 time.sleep(.005)
print(json.dumps(dict(counts=counts,last=last,info=info),indent=2));n.destroy_node();rclpy.shutdown()
'''
try:
 i,o,e=c.exec_command('docker exec amr_debug /bin/bash -c '+shlex.quote('python3 -c '+shlex.quote(code)),timeout=30)
 v=o.read().decode();err=e.read().decode();rc=o.channel.recv_exit_status();d=dict(rc=rc,stdout=v,stderr=err,code=code)
 (out/'writer-counts.json').write_text(json.dumps(d,indent=2)+'\n',encoding='utf-8');print(json.dumps(d,indent=2))
finally:c.close()
