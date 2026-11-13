"""Actual Humble serialization test; ONLY in a network-none isolated container."""
import json
import os
from pathlib import Path
import signal
import struct
import subprocess
import sys
import tempfile
import time
import zlib

if os.environ.get('ROS_DOMAIN_ID')!='200' or os.environ.get('AMR_HISTORY_ISOLATED_TEST')!='1':
    raise RuntimeError('Requires isolated Docker --network none and ROS domain200')
import rclpy
from rclpy.qos import qos_profile_sensor_data
from amr_msgs.msg import SystemStatus,FirmwareDiagnostics,BatteryState,MechanismState,SafetyState,MechanismCommand
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
from std_msgs.msg import ByteMultiArray,UInt64MultiArray

with tempfile.TemporaryDirectory() as directory:
    root=Path(directory)/'history'
    profile_args=['-m','cProfile','-o',directory+'/main.prof'] if os.environ.get('AMR_HISTORY_PROFILE')=='1' else []
    child=subprocess.Popen([sys.executable,*profile_args,'/opt/amr_recorder/main.py','--root',str(root),'run',
                            '--vehicle-id','isolated-test','--host-proc','/proc'])
    rclpy.init();node=rclpy.create_node('history_isolated_fixture')
    messages=[('/system_status',SystemStatus),('/firmware_diagnostics',FirmwareDiagnostics),
        ('/battery_state',BatteryState),('/mechanism_state',MechanismState),('/safety_state',SafetyState),
        ('/wheel/odom',Odometry),('/cmd_vel',Twist),('/mechanism_cmd',MechanismCommand),('/firmware_trace',ByteMultiArray)]
    pubs=[node.create_publisher(kind,topic,qos_profile_sensor_data) for topic,kind in messages]
    acknowledged=[]
    subscription=node.create_subscription(UInt64MultiArray,'/firmware_trace_ack',
        lambda msg:acknowledged.append(list(msg.data)),qos_profile_sensor_data)
    payload=struct.pack('<4H4I',16,0,0,0,123,3,10,20)
    trace=struct.pack('<4sBBHQIQ',b'ATRC',1,7,len(payload),123456,9,1000000)+payload
    trace+=struct.pack('<I',zlib.crc32(trace))
    try:
        deadline=time.monotonic()+12
        while time.monotonic()<deadline:
            if child.poll() is not None:raise RuntimeError('Recorder exited early')
            for publisher,(topic,kind) in zip(pubs,messages):
                msg=kind()
                if topic=='/firmware_diagnostics':msg.interface_version=401;msg.build_id=123
                if topic=='/firmware_trace':msg.data=[bytes((value,)) for value in trace]
                publisher.publish(msg)
            rclpy.spin_once(node,timeout_sec=.08)
        child.send_signal(signal.SIGTERM);child.wait(timeout=20)
        if child.returncode:raise RuntimeError('Recorder shutdown failed')
        state=json.loads((root/'status.json').read_text())
        assert all(state['received'].get(topic,0)>20 for topic,_ in messages),state
        assert [123456,9] in acknowledged,acknowledged
        assert state['queue_drops']==0 and state['write_errors']==0,state
        result=subprocess.run([sys.executable,'/opt/amr_recorder/main.py','--root',str(root),'verify'],capture_output=True,text=True)
        assert result.returncode==0,result.stdout+result.stderr
        print(json.dumps({'result':'PASS','received':state['received'],'durable_ack_count':len(acknowledged),
            'quota_bytes':state['quota_bytes'],'queue_drops':state['queue_drops'],'verification':json.loads(result.stdout)}))
        if profile_args:
            import pstats
            pstats.Stats(directory+'/main.prof').strip_dirs().sort_stats('cumtime').print_stats(25)
    finally:
        if child.poll() is None:child.terminate();child.wait(timeout=20)
        node.destroy_node();rclpy.shutdown()
