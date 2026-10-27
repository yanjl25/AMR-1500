"""Real Humble messages/actions on loopback only. No AMR network access."""
import json,os,subprocess,sys,threading,time
from pathlib import Path
assert os.environ.get('ROS_DOMAIN_ID')=='77' and set(os.listdir('/sys/class/net'))=={'lo'}
sys.path.insert(0,'/amr/firmware/tools')
import rclpy
from rclpy.action import ActionServer,GoalResponse,CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from amr_msgs.action import Rotate
from amr_msgs.msg import SystemStatus,SafetyState,MechanismState,BatteryState
from rotate_startup_guard import mdeg_to_mrad
here=Path(__file__).resolve().parent;out=here/'simulation-01';out.mkdir(exist_ok=False)
rclpy.init();node=rclpy.create_node('isolated_rotate_drop_simulator');group=ReentrantCallbackGroup()
mode='normal';active=False;invalid=False;cut=False;angle=0.;goals=[];cancels=[]
publishers=[node.create_publisher(k,t,qos_profile_sensor_data) for k,t in
    [(SystemStatus,'system_status'),(SafetyState,'safety_state'),(MechanismState,'mechanism_state'),(BatteryState,'battery_state')]]
def publish():
    uptime=int(time.monotonic()*1000)&0xffffffff
    messages=[SystemStatus(uptime_ms=uptime,velocity_valid=True,agent_online=True,health_valid=True,min_free_heap_bytes=10280),
        SafetyState(uptime_ms=uptime,data_valid=True,di_bits=4),
        MechanismState(uptime_ms=uptime,lift_status_valid=True,lift_state=1,rotate_status_valid=True,
            rotate_state=2 if active else 1,rotate_homed=not invalid,rotate_valid=not invalid,
            rotate_position_mrad=0 if invalid else mdeg_to_mrad(round(angle))),
        BatteryState(uptime_ms=uptime,data_valid=True,bms_online=True,pack_ma=500)]
    for p,m in zip(publishers,messages):p.publish(m)
def accept(request):
    goals.append(int(request.action_id));return GoalResponse.REJECT if mode=='reject' else GoalResponse.ACCEPT
def cancel(handle):cancels.append(int(handle.request.action_id));return CancelResponse.ACCEPT
def execute(handle):
    global active,invalid,angle
    active=True;began=time.monotonic();g=handle.request;canceled=False
    while not cut:
        if handle.is_cancel_requested:canceled=True;break
        elapsed=time.monotonic()-began;angle=0 if mode=='no_motion' else min(270000,elapsed*30000)
        if mode=='bad_reference' and elapsed>.5:invalid=True
        handle.publish_feedback(Rotate.Feedback(uptime_ms=int(time.monotonic()*1000)&0xffffffff,
            action_id=g.action_id,phase=6,homed=not invalid,position_valid=not invalid,
            angle_mdeg=round(angle),target_angle_mdeg=270000))
        time.sleep(.03)
    active=False
    if canceled:handle.canceled()
    else:handle.abort()
    return Rotate.Result(action_id=g.action_id,outcome=3 if canceled else 4,reason=0 if canceled else 3,
        stopped_confirmed=True,holding_verified=True)
server=ActionServer(node,Rotate,'rotate',execute_callback=execute,goal_callback=accept,cancel_callback=cancel,callback_group=group)
timer=node.create_timer(.02,publish,callback_group=group)
executor=MultiThreadedExecutor(num_threads=4);executor.add_node(node);thread=threading.Thread(target=executor.spin);thread.start()
reports=[];process=None
try:
    for scenario in ('normal','no_motion','reject','bad_reference'):
        mode=scenario;active=invalid=cut=False;angle=0.;goals.clear();cancels.clear()
        folder=out/scenario;folder.mkdir();log=(folder/'client.log').open('w')
        args=[sys.executable,str(here/'client.py')]
        for name,file in [('out','result.json'),('ready-file','ready.json'),('start-file','start.json'),('status-file','status.json'),('drop-file','drop.json')]:
            args.extend(['--'+name,str(folder/file)])
        process=subprocess.Popen(args,stdout=log,stderr=subprocess.STDOUT);deadline=time.monotonic()+25
        while not (folder/'ready.json').exists() and time.monotonic()<deadline:
            assert process.poll() is None,'Client failed before ready';time.sleep(.02)
        packet=json.loads((folder/'ready.json').read_text());assert packet['state']=='ready'
        # Loopback-only simulator is the only automated start writer.
        (folder/'start.json').write_text(json.dumps(dict(token=packet['token'],action='start')))
        code=process.wait(timeout=30);log.close();result=json.loads((folder/'result.json').read_text())
        assert goals==[2401],'Only one business goal permitted'
        if scenario=='normal':
            assert code==0 and result['passed'] and result['handoff'] and not cancels,result['error']
            handoff=json.loads((folder/'drop.json').read_text());assert handoff['action']=='kill_agent' and 5000<=handoff['travel_mdeg']<=100000
            cut=True
        else:
            assert code==1 and not result['passed'] and not result['handoff'] and not (folder/'drop.json').exists()
            if scenario=='reject':assert 'Goal rejected' in result['error'] and not cancels
            else:assert cancels==[2401],result
        deadline=time.monotonic()+2
        while active and time.monotonic()<deadline:time.sleep(.02)
        assert not active,'Simulated drive remained active'
        reports.append(dict(scenario=scenario,passed=True,goals=list(goals),cancels=list(cancels),client_error=result['error']))
        print(json.dumps(reports[-1]),flush=True)
finally:
    cut=True
    if process is not None and process.poll() is None:process.terminate();process.wait(timeout=5)
    (out/'summary.json').write_text(json.dumps(reports,indent=2))
    executor.shutdown(timeout_sec=5);thread.join(timeout=5);server.destroy();node.destroy_node();rclpy.shutdown()
assert len(reports)==4
