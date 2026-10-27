"""Isolated DOMAIN77, network-none Action simulator; cannot reach the AMR."""
import json,math,os,subprocess,sys,threading,time
from pathlib import Path
assert os.environ.get('ROS_DOMAIN_ID')=='77'
assert set(os.listdir('/sys/class/net'))=={'lo'},'Simulator must run with --network none'
sys.path.insert(0,'/amr/firmware/tools')
import rclpy
from rclpy.action import ActionServer,GoalResponse,CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from amr_msgs.action import Rotate
from amr_msgs.msg import SystemStatus,SafetyState,MechanismState,BatteryState
from rotate_startup_guard import position_route_mdeg,mdeg_to_mrad
here=Path(__file__).resolve().parent;out=here/os.environ.get('SIMULATION_RUN','simulation-01');out.mkdir(exist_ok=False)
rclpy.init();node=rclpy.create_node('isolated_rotate_simulator');group=ReentrantCallbackGroup()
mode='normal';angle=0.;active=False;goals=[];cancels=[]
publishers=[node.create_publisher(k,t,qos_profile_sensor_data) for k,t in
    [(SystemStatus,'system_status'),(SafetyState,'safety_state'),(MechanismState,'mechanism_state'),(BatteryState,'battery_state')]]
def publish():
    uptime=int(time.monotonic()*1000)&0xffffffff
    messages=[SystemStatus(uptime_ms=uptime,velocity_valid=True,left_mm_s=0,right_mm_s=0,agent_online=True,
        health_valid=True,watchdog_unhealthy_count=0,min_free_heap_bytes=10280,accepted_commands=0),
        SafetyState(uptime_ms=uptime,data_valid=True,di_bits=4,safety_latches=0,blocked_directions=0),
        MechanismState(uptime_ms=uptime,lift_status_valid=True,lift_state=1,rotate_status_valid=True,
            rotate_state=2 if active else 1,rotate_homed=True,rotate_valid=True,rotate_position_mrad=mdeg_to_mrad(angle%360000)),
        BatteryState(uptime_ms=uptime,data_valid=True,bms_online=True,charging=False,pack_ma=500)]
    for p,m in zip(publishers,messages):p.publish(m)
def accept(request):
    goals.append(int(request.action_id));return GoalResponse.REJECT if mode=='reject' else GoalResponse.ACCEPT
def cancel(handle):
    cancels.append(int(handle.request.action_id));return CancelResponse.REJECT if mode=='cancel_reject' else CancelResponse.ACCEPT
def execute(handle):
    global active,angle
    g=handle.request;active=True;start=angle;delta=position_route_mdeg(round(angle),g.target_angle_mdeg);began=time.monotonic()
    canceled=False
    while True:
        elapsed=time.monotonic()-began
        if handle.is_cancel_requested:canceled=True;break
        traveled=min(abs(delta),elapsed*g.max_speed_mdeg_s*(.5 if mode in ('no_feedback','underspeed') else 1));angle=start+(traveled if delta>=0 else -traveled)
        if mode!='no_feedback':
            f=Rotate.Feedback(uptime_ms=int(time.monotonic()*1000)&0xffffffff,action_id=g.action_id,
                phase=5,homed=True,position_valid=True,angle_mdeg=round(angle)%360000,target_angle_mdeg=g.target_angle_mdeg)
            handle.publish_feedback(f)
        if traveled>=abs(delta):break
        # Update the simulated encoder faster than the 50ms publisher. A 40ms
        # staircase can fabricate 80ms of movement inside one 50ms timestamp.
        time.sleep(.005)
    active=False
    if canceled:handle.canceled()
    else:handle.succeed()
    return Rotate.Result(action_id=g.action_id,outcome=3 if canceled else 2,reason=0,
        homed=True,position_valid=True,final_angle_mdeg=round(angle)%360000,stopped_confirmed=True,holding_verified=True)
server=ActionServer(node,Rotate,'rotate',execute_callback=execute,goal_callback=accept,cancel_callback=cancel,callback_group=group)
timer=node.create_timer(.05,publish,callback_group=group)
executor=MultiThreadedExecutor(num_threads=4);executor.add_node(node);thread=threading.Thread(target=executor.spin);thread.start()
reports=[];process=None
try:
    for scenario in ('normal','reject','no_feedback','underspeed'):
        mode=scenario;angle=0.;active=False;goals.clear();cancels.clear()
        folder=out/scenario;folder.mkdir();log=(folder/'client.log').open('w')
        args=[sys.executable,str(here/'client.py'),'--out',str(folder/'result.json'),'--ready-file',str(folder/'ready.json'),
            '--start-file',str(folder/'start.json'),'--status-file',str(folder/'status.json')]
        process=subprocess.Popen(args,stdout=log,stderr=subprocess.STDOUT);deadline=time.monotonic()+25
        while not (folder/'ready.json').exists() and time.monotonic()<deadline:
            assert process.poll() is None,'Simulation client failed before ready';time.sleep(.02)
        # Simulator-only nonce click; this script refuses all non-loopback NICs.
        packet=json.loads((folder/'ready.json').read_text());assert packet['state']=='ready'
        (folder/'start.json').write_text(json.dumps(dict(token=packet['token'],action='start')))
        result_code=process.wait(timeout=90);log.close();result=json.loads((folder/'result.json').read_text())
        if scenario=='normal':
            assert result_code==0 and result['passed'] and len(result['results'])==4,result.get('error')
            assert goals==list(range(2501,2505)) and not cancels
        elif scenario=='reject':assert result_code==1 and not result['passed'] and len(goals)==1 and not active
        elif scenario=='underspeed':
            assert result_code==1 and not result['passed'] and goals==[2501] and not active
            assert 'sustained' in result['error'] and not cancels
        else:
            assert result_code==1 and not result['passed'] and goals==[2501] and cancels==[2501] and not active
            assert any(e['event']=='cleanup_terminal' and e['status']==5 for e in result['events'])
        reports.append(dict(scenario=scenario,passed=True,goals=list(goals),cancels=list(cancels),client_error=result['error']))
        print(json.dumps(reports[-1]),flush=True)
finally:
    if process is not None and process.poll() is None:process.terminate();process.wait(timeout=10)
    (out/'summary.json').write_text(json.dumps(reports,indent=2))
    executor.shutdown(timeout_sec=5);thread.join(timeout=5);server.destroy();node.destroy_node();rclpy.shutdown()
assert len(reports)==4
