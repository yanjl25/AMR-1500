"""One locally gated Goal; hand over to independent Agent-kill controller."""
import argparse,json,secrets,sys,time,uuid
from pathlib import Path
sys.path.insert(0,'/amr/firmware/tools')
import rclpy
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_sensor_data
from rosidl_runtime_py.convert import message_to_ordereddict as convert
from amr_msgs.action import Rotate
from amr_msgs.msg import SystemStatus,SafetyState,MechanismState,BatteryState
from action_msgs.srv import CancelGoal
from unique_identifier_msgs.msg import UUID
from lift_jog_controller import publish_gate
from rotate_startup_guard import PositionProgress,mrad_to_mdeg,circular_error_mdeg,position_route_mdeg
from rotate_drop_guard import live_states

def goal():return Rotate.Goal(operation=1,action_id=2401,valid_for_ms=1000,target_angle_mdeg=270000,
    max_speed_mdeg_s=30000,execution_timeout_ms=20000)

def main():
    p=argparse.ArgumentParser()
    for name in ('out','ready-file','start-file','status-file','drop-file'):p.add_argument('--'+name)
    p.add_argument('--dry-run',action='store_true');args=p.parse_args()
    if args.dry_run:
        from rclpy.serialization import serialize_message,deserialize_message
        g=deserialize_message(serialize_message(goal()),Rotate.Goal)
        assert g.action_id==2401 and g.execution_timeout_ms==20000 and g.max_speed_mdeg_s==30000
        assert len(serialize_message(Rotate.Impl.SendGoalService.Request(goal_id=UUID(uuid=list(uuid.uuid4().bytes)),goal=g)))<1200
        print('PASS: Goal/SendGoal serialized; no node or commands');return
    assert all((args.out,args.ready_file,args.start_file,args.status_file,args.drop_file))
    out,ready,start,status,drop=map(Path,(args.out,args.ready_file,args.start_file,args.status_file,args.drop_file))
    assert not any(x.exists() for x in (out,ready,start,status,drop))
    latest={};events=[];feedback=[];subs=[];node=None;handle=None;result_future=None;gid=None
    passed=False;error=None;sent=False;handed=False;feedback_at=None;progress=None;feedback_fault=False
    stage='checking';token=secrets.token_hex(16)
    def event(name,**fields):
        row=dict(event=name,wall_time=time.time(),**fields);events.append(row);print(json.dumps(row),flush=True)
    def checkpoint():publish_gate(status,dict(state=stage,wall_time=time.time(),error=error))
    def pump(seconds=.05,check=True):
        until=time.monotonic()+seconds
        while time.monotonic()<until:rclpy.spin_once(node,timeout_sec=.01)
        if check:live_states(latest,time.monotonic());assert not feedback_fault,'Invalid Action feedback'
        checkpoint()
    def wait(future,seconds=5,check=True):
        until=time.monotonic()+seconds
        while not future.done() and time.monotonic()<until:pump(check=check)
        assert future.done() and future.exception() is None,'RPC deadline/failure'
        return future.result()
    def receive_feedback(message):
        nonlocal feedback_at,feedback_fault
        if not sent or message.feedback.action_id!=2401:return
        data=convert(message.feedback);feedback.append(dict(at=time.monotonic(),data=data));feedback_at=time.monotonic()
        feedback_fault=feedback_fault or bool(data['faults']) or not data['homed'] or not data['position_valid']
    try:
        rclpy.init();node=rclpy.create_node('rotate_agent_drop_client')
        for name,kind,topic in [('drive',SystemStatus,'system_status'),('system',SystemStatus,'system_status'),
            ('safety',SafetyState,'safety_state'),('mechanism',MechanismState,'mechanism_state'),('battery',BatteryState,'battery_state')]:
            def receive(msg,name=name):
                latest[name]=(time.monotonic(),convert(msg))
                if name=='mechanism' and sent and msg.rotate_valid and msg.rotate_homed:
                    progress.observe(mrad_to_mdeg(msg.rotate_position_mrad),msg.uptime_ms/1000)
            subs.append(node.create_subscription(kind,topic,receive,qos_profile_sensor_data))
        client=ActionClient(node,Rotate,'rotate');cancel=node.create_client(CancelGoal,'rotate/_action/cancel_goal')
        assert client.wait_for_server(timeout_sec=15) and cancel.wait_for_service(timeout_sec=5)
        deadline=time.monotonic()+20
        while len(latest)<5 and time.monotonic()<deadline:pump(check=False)
        live_states(latest,time.monotonic(),stationary=True)
        assert abs(circular_error_mdeg(mrad_to_mdeg(latest['mechanism'][1]['rotate_position_mrad']),0))<=3000
        stage='ready';event('ready_no_goal');deadline=time.monotonic()+600
        while time.monotonic()<deadline:
            live_states(latest,time.monotonic(),stationary=True);checkpoint()
            publish_gate(ready,dict(state='ready',token=token,detail='30°/s逆时针；实际运动约1秒后自动终止Agent，观察停车'))
            if start.exists():
                assert json.loads(start.read_text(encoding='utf-8'))==dict(token=token,action='start')
                assert 0<=time.time()-start.stat().st_mtime<2;break
            pump(.1)
        else:raise AssertionError('Local start timeout; no goal')
        live_states(latest,time.monotonic(),stationary=True)
        m=latest['mechanism'][1];angle=mrad_to_mdeg(m['rotate_position_mrad'])
        progress=PositionProgress(angle,m['uptime_ms']/1000,position_route_mdeg(angle,270000))
        g=goal();g.stamp=node.get_clock().now().to_msg();gid=UUID(uuid=list(uuid.uuid4().bytes))
        sent=True;stage='running';began=time.monotonic();accepted_wall=time.time()
        handle=wait(client.send_goal_async(g,feedback_callback=receive_feedback,goal_uuid=gid));assert handle.accepted,'Goal rejected; no retry'
        event('accepted',uuid=[int(x) for x in gid.uuid]);result_future=handle.get_result_async();moving_at=None
        publish_gate(ready,dict(state='running',token=token,detail='旋转中，稍后自动断开Agent；正常只观察，异常按急停'))
        while True:
            pump()
            assert not result_future.done(),'Unexpected terminal before loss'
            assert time.monotonic()-(feedback_at or began)<(.7 if feedback_at else 2),'Action feedback missing/stale'
            assert time.monotonic()-began<5,'Motion/handoff deadline'
            if progress.travel>=5000 and latest['mechanism'][1]['rotate_state'] in (2,3) and moving_at is None:
                moving_at=time.monotonic();event('motion_observed',travel_mdeg=progress.travel)
            if moving_at is not None and time.monotonic()-moving_at>=1:
                assert 5000<=progress.travel<=100000,'Handoff travel outside envelope'
                # Ownership ends here. The independent supervisor has the only
                # authority to kill Agent. Never cancel or reconnect this node.
                stage='handed_off';checkpoint()
                publish_gate(drop,dict(token=token,action='kill_agent',action_id=2401,wall_time=time.time(),
                    accepted_wall=accepted_wall,travel_mdeg=progress.travel,states={k:v[1] for k,v in latest.items()}))
                handed=True;passed=True;event('handoff_no_cancel',travel_mdeg=progress.travel);break
    except BaseException as exc:
        error=type(exc).__name__+': '+str(exc);event('aborted_no_retry',error=error)
        if sent and not handed and (result_future is None or not result_future.done()):
            try:
                request=CancelGoal.Request();request.goal_info.goal_id=gid
                response=wait(cancel.call_async(request),check=False);event('cleanup_cancel',code=response.return_code)
                if handle is not None and handle.accepted:
                    if result_future is None:result_future=handle.get_result_async()
                    wait(result_future,seconds=8,check=False)
            except BaseException as cleanup:event('cleanup_failed_use_estop',error=str(cleanup))
        stage='failed';publish_gate(ready,dict(state='aborted',token='',detail=error+'；请按急停'))
    finally:
        checkpoint();out.write_text(json.dumps(dict(passed=passed,handoff=handed,error=error,events=events,feedback=feedback),ensure_ascii=False,indent=2)+'\n',encoding='utf-8')
        if node is not None:node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
    if not passed:raise SystemExit(1)
if __name__=='__main__':main()
