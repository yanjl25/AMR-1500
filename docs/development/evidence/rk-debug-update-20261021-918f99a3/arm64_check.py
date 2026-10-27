import hashlib, importlib.util, json
from pathlib import Path
import xml.etree.ElementTree as ET
from ament_index_python.packages import get_package_share_directory
from rclpy.serialization import serialize_message, deserialize_message
from amr_msgs.msg import MechanismCommand, MechanismState, FirmwareDiagnostics, SystemStatus, SafetyState, BatteryState, LightCommand
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
m=json.loads(Path('/project/manifest.json').read_text())
share=Path(get_package_share_directory('amr_msgs'))
assert ET.parse(share/'package.xml').findtext('version')=='0.4.0'
for name,digest in m['SDK']['messages'].items():assert sha(share/name)==digest,name
for src,dest in [('tools/amr_debug_monitor.py','/opt/amr_debug/amr_debug_monitor.py'),('tools/fastdds_udp_only.xml','/opt/amr_debug/fastdds_udp_only.xml'),('rk3576/debug/entrypoint.sh','/opt/amr_debug/entrypoint.sh')]:assert sha('/project/'+src)==sha(dest),src
sizes={}
for cls in [MechanismCommand,MechanismState,FirmwareDiagnostics,SystemStatus,SafetyState,BatteryState,LightCommand,Twist,Odometry]:
 msg=cls()
 if cls is Odometry:msg.header.frame_id='odom';msg.child_frame_id='base_link'
 raw=serialize_message(msg);assert deserialize_message(raw,cls)==msg;sizes[cls.__name__]=len(raw)
assert sizes['Odometry']==724
assert not hasattr(__import__('amr_msgs.msg',fromlist=['MotionCommand']),'MotionCommand')
assert not (share/'action').exists()
spec=importlib.util.spec_from_file_location('monitor','/opt/amr_debug/amr_debug_monitor.py');module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
gate=module.VersionGate(int(m['firmware']['build_id'],0))
assert not gate.accept(300,gate.build_id,1,0)
assert gate.accept(400,gate.build_id,10,0)
assert not gate.accept(400,gate.build_id,10,1)
assert gate.accept(400,gate.build_id,20,1)
assert not gate.fresh(4)
assert gate.accept(400,gate.build_id,30,5)
assert not gate.accept(400,gate.build_id+1,40,6)
result={'status':'passed','architecture':'ARM64','SDK_version':'0.4.0','seven_installed_messages_hashes_matched':True,'installed_monitor_profile_entrypoint_match_frozen_source':True,'serialized_bytes':sizes,'installed_monitor_version_gate':'passed','hardware_connected':False}
Path('/records/arm64-sdk-check.json').write_text(json.dumps(result,indent=2)+'\n')
print(json.dumps(result))
