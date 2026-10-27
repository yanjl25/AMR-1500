"""Isolated simulator: no external NICs, no AMR Agent, no physical motion."""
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
rclpy.init();node=rclpy.create_node('isolated_rotate_estop_simulator');group=ReentrantCallbackGroup()
mode='normal';active=False;pressed=False;invalid=False;angle=0.;goals=[];cancels=[]
publishers=[node.create_publisher(k,t,qos_profile_sensor_data) for k,t in
    [(SystemStatus,'system_status'),(SafetyState,'safety_state'),(MechanismState,'mechanism_state'),(BatteryState,'battery_state')]]
def publish():
    uptime=int(time.monotonic()*1000)&0xffffffff
    messages=[SystemStatus(uptime_ms=uptime,velocity_valid=True,left_mm_s=0,right_mm_s=0,agent_online=True,
        health_valid=True,watchdog_unhealthy_count=0,min_free_heap_bytes=10280,accepted_commands=0),
        SafetyState(uptime_ms=uptime,data_valid=True,di_bits=0x84 if pressed else 4,safety_latches=1 if pressed else 0,blocked_directions=255 if pressed else 0),
        MechanismState(uptime_ms=uptime,lift_status_valid=True,lift_state=1,rotate_status_valid=True,
            rotate_state=(2 if active else 4) if pressed else (2 if active else 1),rotate_homed=not(pressed or invalid),
            rotate_valid=not(pressed or invalid),rotate_fault_code=0x8003 if pressed and not active else 0,
            rotate_position_mrad=0 if pressed or invalid else mdeg_to_mrad(round(angle))),
        BatteryState(uptime_ms=uptime,data_valid=True,bms_online=True,charging=False,pack_ma=500)]
    for p,m in zip(publishers,messages):p.publish(m)
def accept(request):
    goals.append(int(request.action_id));return GoalResponse.REJECT if mode=='reject' else GoalResponse.ACCEPT
def cancel(handle):cancels.append(int(handle.request.action_id));return CancelResponse.ACCEPT
def execute(handle):
    global active,pressed,invalid,angle
    active=True;began=time.monotonic();g=handle.request;canceled=False
    while True:
        elapsed=time.monotonic()-began
        if handle.is_cancel_requested:canceled=True;break
        angle=min(270000,elapsed*30000)
        if mode=='normal' and elapsed>=1:
            pressed=True
            f=Rotate.Feedback(uptime_ms=int(time.monotonic()*1000)&0xffffffff,action_id=g.action_id,phase=7,
                homed=False,position_valid=False,angle_mdeg=round(angle),target_angle_mdeg=270000)
            handle.publish_feedback(f);time.sleep(.4);break
        if mode=='bad_reference' and elapsed>=.5:invalid=True
        f=Rotate.Feedback(uptime_ms=int(time.monotonic()*1000)&0xffffffff,action_id=g.action_id,phase=6,
            homed=not invalid,position_valid=not invalid,angle_mdeg=round(angle),target_angle_mdeg=270000)
        handle.publish_feedback(f)
        if angle>=270000:break
        time.sleep(.03)
    active=False
    if pressed:handle.abort()
    elif canceled:handle.canceled()
    else:handle.succeed()
    return Rotate.Result(action_id=g.action_id,outcome=4 if pressed else 3 if canceled else 2,reason=3 if pressed else 0,
        homed=not pressed,position_valid=not pressed,final_angle_mdeg=round(angle),stopped_confirmed=True,holding_verified=True)
server=ActionServer(node,Rotate,'rotate',execute_callback=execute,goal_callback=accept,cancel_callback=cancel,callback_group=group)
timer=node.create_timer(.02,publish,callback_group=group)
executor=MultiThreadedExecutor(num_threads=4);executor.add_node(node);thread=threading.Thread(target=executor.spin);thread.start()
reports=[];process=None
try:
    for scenario in ('normal','no_press','reject','bad_reference'):
        mode=scenario;active=pressed=invalid=False;angle=0.;goals.clear();cancels.clear()
        folder=out/scenario;folder.mkdir();log=(folder/'client.log').open('w')
        args=[sys.executable,str(here/'client.py'),'--out',str(folder/'result.json'),'--ready-file',str(folder/'ready.json'),
            '--start-file',str(folder/'start.json'),'--status-file',str(folder/'status.json')]
        process=subprocess.Popen(args,stdout=log,stderr=subprocess.STDOUT);deadline=time.monotonic()+25
        while not (folder/'ready.json').exists() and time.monotonic()<deadline:
            assert process.poll() is None,'Simulation failed before ready';time.sleep(.02)
        packet=json.loads((folder/'ready.json').read_text());assert packet['state']=='ready'
        # Allowed only here: this process has no network interface except lo.
        (folder/'start.json').write_text(json.dumps(dict(token=packet['token'],action='start')))
        code=process.wait(timeout=35);log.close();result=json.loads((folder/'result.json').read_text())
        assert goals==[2301] and not active,'No repeated goal or lingering motion'
        if scenario=='normal':
            assert code==0 and result['passed'] and not cancels,result['error']
            assert result['result']['outcome']==4 and result['result']['reason']==3
        else:
            assert code==1 and not result['passed']
            if scenario=='no_press':assert 'No physical ESTOP' in result['error'] and cancels==[2301]
            elif scenario=='reject':assert 'Goal rejected' in result['error'] and not cancels
            else:assert ('matching ESTOP' in result['error'] or 'Safety caught up' in result['error']) and cancels==[2301],result['error']
        reports.append(dict(scenario=scenario,passed=True,goals=list(goals),cancels=list(cancels),client_error=result['error']))
        print(json.dumps(reports[-1]),flush=True)
finally:
    if process is not None and process.poll() is None:process.terminate();process.wait(timeout=5)
    (out/'summary.json').write_text(json.dumps(reports,indent=2))
    executor.shutdown(timeout_sec=5);thread.join(timeout=5);server.destroy();node.destroy_node();rclpy.shutdown()
assert len(reports)==4
