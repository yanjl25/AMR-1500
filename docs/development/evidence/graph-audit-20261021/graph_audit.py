from pathlib import Path
import getpass,json,shlex,time
import paramiko
fw=Path(__file__).resolve().parents[2];out=Path(__file__).resolve().parent
c=paramiko.SSHClient();c.load_host_keys(str(fw/'build/rk-inspection-20261021/known_hosts'));c.set_missing_host_key_policy(paramiko.RejectPolicy())
password=getpass.getpass('RK SSH password (not stored): ')
c.connect('192.168.58.2',username='neardi',password=password,timeout=10,allow_agent=False,look_for_keys=False);del password
results={}
def run(key,cmd):
    i,o,e=c.exec_command(cmd,timeout=45);v=o.read().decode('utf-8','replace');err=e.read().decode('utf-8','replace');rc=o.channel.recv_exit_status()
    results[key]={'command':cmd,'stdout':v,'stderr':err,'rc':rc}
    print(key,rc,v[-16000:],err,flush=True)
    (out/'results.json').write_text(json.dumps(results,ensure_ascii=False,indent=2)+'\n',encoding='utf-8')
try:
    run('processes',"docker ps --format '{{.Names}} {{.Image}}'; ps -eo pid,ppid,args | grep -E 'micro_ros_agent|amr_drive|ahrs|hi_ros|ros2 launch' | grep -v grep")
    graph='''import rclpy,json,time
from rclpy.node import Node
rclpy.init();n=Node('graph_source_audit');end=time.monotonic()+6
while time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.2)
def ep(x):return dict(node=x.node_name,namespace=x.node_namespace,type=x.topic_type,gid=list(x.endpoint_gid),qos=str(x.qos_profile))
d={'nodes':n.get_node_names_and_namespaces(),'topics':{}}
for t in ['/NED_odometry','/wheel/odom','/cmd_vel','/mechanism_cmd','/motion_cmd','/imu','/gps/fix']:
 d['topics'][t]={'publishers':[ep(x) for x in n.get_publishers_info_by_topic(t)],'subscribers':[ep(x) for x in n.get_subscriptions_info_by_topic(t)]}
for name,ns in n.get_node_names_and_namespaces():
 if name in ['amr_drive','ahrs_bringup','hi_ros2_node']:
  try:d.setdefault('node_topics',[]).append(dict(name=name,ns=ns,pub=n.get_publisher_names_and_types_by_node(name,ns),sub=n.get_subscriber_names_and_types_by_node(name,ns)))
  except Exception as e:d.setdefault('errors',[]).append(str(e))
print(json.dumps(d,indent=2));n.destroy_node();rclpy.shutdown()
'''
    run('live_graph','docker exec amr_debug /bin/bash -c '+shlex.quote('python3 -c '+shlex.quote(graph)))
    sample='''import rclpy,json,time
from rclpy.node import Node
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
rclpy.init();n=Node('odometry_source_audit');d={}
def cb(t,m):
 if t not in d:d[t]=dict(frame_id=m.header.frame_id,child_frame_id=m.child_frame_id,stamp=dict(sec=m.header.stamp.sec,nanosec=m.header.stamp.nanosec),position=dict(x=m.pose.pose.position.x,y=m.pose.pose.position.y,z=m.pose.pose.position.z),velocity=dict(x=m.twist.twist.linear.x,y=m.twist.twist.linear.y,z=m.twist.twist.linear.z,wz=m.twist.twist.angular.z))
s=[n.create_subscription(Odometry,t,lambda m,t=t:cb(t,m),qos_profile_sensor_data) for t in ['/NED_odometry','/wheel/odom']]
end=time.monotonic()+6
while time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.2)
print(json.dumps(d,indent=2));n.destroy_node();rclpy.shutdown()
'''
    run('odom_samples','docker exec amr_debug /bin/bash -c '+shlex.quote('python3 -c '+shlex.quote(sample)))
    run('startup_sources',"docker exec ros2_humble_arm64 /bin/bash --noprofile --norc -c "+shlex.quote("find /amr_ws/startup -maxdepth 2 -type f -print; grep -R -n -E 'NED_odometry|amr_drive|hi_ros2|ahrs' /amr_ws/startup /amr_ws/chassis_ws/install/share /amr_ws/chassis_ws/install/*/share 2>/dev/null | head -100"))
finally:c.close()
