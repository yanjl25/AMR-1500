"""Read-only ROS observer, run inside existing RK ROS environment; no publishers/services/Agent."""
import json,time
from datetime import datetime,timezone
import rclpy
from rclpy.qos import QoSProfile,ReliabilityPolicy,DurabilityPolicy
from rosidl_runtime_py.utilities import get_message
rclpy.init();node=rclpy.create_node('ota_service_idle_observer')
qos=QoSProfile(depth=10,reliability=ReliabilityPolicy.BEST_EFFORT,durability=DurabilityPolicy.VOLATILE)
topics={'/wheel/odom':'nav_msgs/msg/Odometry','/mechanism_state':'amr_msgs/msg/MechanismState','/safety_state':'amr_msgs/msg/SafetyState','/firmware_diagnostics':'amr_msgs/msg/FirmwareDiagnostics','/system_status':'amr_msgs/msg/SystemStatus'}
records={};subscriptions=[];errors={};started=time.monotonic()
for topic,kind in topics.items():
 try:
  cls=get_message(kind);records[topic]={'count':0,'last':None,'max_gap_s':0,'per_second':[0]*60,'build_ids':[]}
  def callback(msg,topic=topic):
   elapsed=time.monotonic()-started-5
   if not 0<=elapsed<60:return
   d=records[topic];d['count']+=1;d['per_second'][min(59,int(elapsed))]+=1
   if d['last'] is not None:d['max_gap_s']=max(d['max_gap_s'],elapsed-d['last'])
   d['last']=elapsed
   if hasattr(msg,'build_id'):
    if int(msg.build_id) not in d['build_ids']:d['build_ids'].append(int(msg.build_id))
    if 'last_uptime_ms' in d and int(msg.uptime_ms)<d['last_uptime_ms']:d['uptime_decreases']=d.get('uptime_decreases',0)+1
    d['last_uptime_ms']=int(msg.uptime_ms)
    for field in ['free_heap_bytes','min_free_heap_bytes']:
     value=int(getattr(msg,field));d[field+'_min']=min(d.get(field+'_min',value),value);d[field+'_max']=max(d.get(field+'_max',value),value)
    d['startup_blocks_last']=int(msg.startup_blocks);d['startup_permits_last']=int(msg.startup_permits)
    d['stack_measurement_valid_last']=bool(msg.stack_measurement_valid);d['minimum_stack_free_bytes_last']=int(msg.minimum_stack_free_bytes)
  subscriptions.append(node.create_subscription(cls,topic,callback,qos))
 except Exception as exc:errors[topic]=str(exc)
try:
 while time.monotonic()-started<65:rclpy.spin_once(node,timeout_sec=.05)
 services=dict(node.get_service_names_and_types())
 result={'utc':datetime.now(timezone.utc).isoformat(),'warmup_s':5,'window_s':60,'topics':records,'type_errors':errors,'services':services,'nodes':node.get_node_names_and_namespaces(),'motion_commands_sent':0,'service_calls_sent':0,'pass_scope':'only topic reception/idle graph; no service invocation or motion acceptance'}
 print(json.dumps(result,ensure_ascii=False),flush=True)
finally:node.destroy_node();rclpy.shutdown()
