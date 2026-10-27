"""Empty-load four-goal 100deg/s POSITION group; no HOME or retries."""
import argparse,json,math,secrets,time,uuid,sys
from pathlib import Path
sys.path.insert(0,'/amr/firmware/tools')
import rclpy
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_sensor_data
from rosidl_runtime_py.convert import message_to_ordereddict as convert
from amr_msgs.action import Rotate
from amr_msgs.msg import SystemStatus,SafetyState,MechanismState,BatteryState
from action_msgs.msg import GoalStatus
from action_msgs.srv import CancelGoal
from unique_identifier_msgs.msg import UUID
from lift_jog_controller import publish_gate
from speed_window import SpeedWindow
from rotate_startup_guard import check_position_states,position_route_mdeg,circular_error_mdeg,PositionProgress,mrad_to_mdeg

TARGETS=(180000,0,-180000,0)
def goal(index):
    return Rotate.Goal(operation=1,action_id=2501+index,valid_for_ms=1000,
        target_angle_mdeg=TARGETS[index],max_speed_mdeg_s=100000,execution_timeout_ms=20000)
def main():
    p=argparse.ArgumentParser(description=__doc__)
    for name in ('out','ready-file','start-file','status-file'):p.add_argument('--'+name)
    p.add_argument('--dry-run',action='store_true');args=p.parse_args()
    if args.dry_run:
        from rclpy.serialization import serialize_message,deserialize_message
        for i,target in enumerate(TARGETS):
            g=deserialize_message(serialize_message(goal(i)),Rotate.Goal)
            assert g.target_angle_mdeg==target and g.max_speed_mdeg_s==100000 and g.operation==1
            request=Rotate.Impl.SendGoalService.Request(goal_id=UUID(uuid=list(uuid.uuid4().bytes)),goal=g)
            assert len(serialize_message(request))<1200
            json.dumps([int(v) for v in request.goal_id.uuid])
        print('PASS: 4 real Humble goals/SendGoal requests and UUID JSON; no node, no commands')
        return
    assert all((args.out,args.ready_file,args.start_file,args.status_file))
    out,ready,start,status=map(Path,(args.out,args.ready_file,args.start_file,args.status_file))
    assert not any(x.exists() for x in (out,ready,start,status)),'Fresh paths required; no replay'
    latest={};samples=[];feedback=[];events=[];subs=[];results=[]
    node=None;client=None;cancel_client=None;handle=None;pending=None;result_future=None
    current_uuid=None;goal_sent=False;cancel_sent=False;progress=None;feedback_error=None;feedback_at=None;speed_window=None
    error=None;passed=False;token=secrets.token_hex(16)
    def event(name,**fields):
        row=dict(event=name,wall_time=time.time(),**fields);events.append(row);print(json.dumps(row),flush=True)
    def checkpoint(state):
        publish_gate(status,dict(state=state,wall_time=time.time(),error=error,completed=len(results),last_states={k:v[1] for k,v in latest.items()}))
    def save():
        out.write_text(json.dumps(dict(passed=passed,error=error,targets_mdeg=TARGETS,events=events,
            results=results,feedback=feedback,samples=samples),ensure_ascii=False,indent=2)+'\n',encoding='utf-8')
    def guard(stationary=False):
        check_position_states(latest,time.monotonic(),stationary=stationary)
        assert feedback_error is None,feedback_error
    def spin(duration,check=True):
        until=time.monotonic()+duration
        while time.monotonic()<until:
            rclpy.spin_once(node,timeout_sec=.02)
            if check:guard()
    def wait(future,seconds=5,check=True):
        until=time.monotonic()+seconds
        while not future.done() and time.monotonic()<until:
            rclpy.spin_once(node,timeout_sec=.02)
            if check:guard()
        assert future.done() and future.exception() is None,'Action RPC timeout/failure'
        return future.result()
    def hold(seconds):
        deadline=time.monotonic()+seconds+5;stable=None;angles=[]
        while time.monotonic()<deadline:
            spin(.05);m=latest['mechanism'][1]
            if m['rotate_state']!=1:stable=None;angles=[];continue
            if stable is None:stable=time.monotonic()
            angles.append(m['rotate_position_mrad'])
            assert abs(circular_error_mdeg(mrad_to_mdeg(angles[-1]-angles[0]),0))<=172,'Position drift during holding'
            samples.append(dict(at=time.monotonic(),states={k:v[1] for k,v in latest.items()}))
            checkpoint('holding')
            if time.monotonic()-stable>=seconds:return
        raise AssertionError('Stationary holding timeout')
    def receive_feedback(message):
        nonlocal feedback_at,feedback_error
        if not goal_sent or int(message.feedback.action_id)!=2501+len(results):return
        at=time.monotonic();data=convert(message.feedback);feedback.append(dict(at=at,data=data))
        if not data['homed'] or not data['position_valid'] or data['faults']:
            feedback_error='Action feedback reference/fault invalid'
        feedback_at=at
    try:
        rclpy.init();node=rclpy.create_node('rotate_work100_client')
        for name,kind,topic in [('drive',SystemStatus,'system_status'),('system',SystemStatus,'system_status'),
            ('safety',SafetyState,'safety_state'),('mechanism',MechanismState,'mechanism_state'),('battery',BatteryState,'battery_state')]:
            def receive(msg,name=name):
                nonlocal feedback_error
                at=time.monotonic();latest[name]=(at,convert(msg))
                if name=='mechanism' and goal_sent:
                    try:progress.observe(mrad_to_mdeg(msg.rotate_position_mrad),msg.uptime_ms/1000);speed_window.observe(progress.travel,msg.uptime_ms)
                    except AssertionError as exc:feedback_error=str(exc)
            subs.append(node.create_subscription(kind,topic,receive,qos_profile_sensor_data))
        client=ActionClient(node,Rotate,'rotate');cancel_client=node.create_client(CancelGoal,'rotate/_action/cancel_goal')
        assert client.wait_for_server(timeout_sec=15),'Rotate server missing'
        assert cancel_client.wait_for_service(timeout_sec=5),'Cancel service missing'
        until=time.monotonic()+20
        while len(latest)<5 and time.monotonic()<until:spin(.05,check=False)
        guard(stationary=True);assert abs(circular_error_mdeg(mrad_to_mdeg(latest['mechanism'][1]['rotate_position_mrad']),0))<=3000,'Start must be at HOME center'
        event('preflight_ready_no_goals');deadline=time.monotonic()+600;clicked=False
        while time.monotonic()<deadline:
            guard(stationary=True);checkpoint('ready')
            publish_gate(ready,dict(state='ready',token=token,detail='100°/s：+180→0→−180→0；末尾保持5秒；核对实际高速段'))
            if start.exists():
                assert json.loads(start.read_text(encoding='utf-8'))==dict(token=token,action='start'),'Invalid local nonce'
                assert 0<=time.time()-start.stat().st_mtime<2,'Stale local start'
                clicked=True;break
            spin(.1)
        assert clicked,'Local start timed out; no goals sent'
        for i,target in enumerate(TARGETS):
            guard(stationary=True);g=goal(i);current_uuid=UUID(uuid=list(uuid.uuid4().bytes))
            current_angle=mrad_to_mdeg(latest['mechanism'][1]['rotate_position_mrad'])
            route=position_route_mdeg(current_angle,target)
            progress=PositionProgress(current_angle,latest['mechanism'][1]['uptime_ms']/1000,route,max_speed_mdeg_s=120000);speed_window=SpeedWindow(latest['mechanism'][1]['uptime_ms']);feedback_error=None;feedback_at=None
            handle=None;pending=None;result_future=None;goal_sent=False;cancel_sent=False;cancel_at=None
            g.stamp=node.get_clock().now().to_msg()
            pending=client.send_goal_async(g,feedback_callback=receive_feedback,goal_uuid=current_uuid);goal_sent=True
            handle=wait(pending);assert handle.accepted,'Goal rejected; no retry'
            began=time.monotonic();event('accepted',action_id=g.action_id,target_mdeg=target,route_mdeg=route,uuid=[int(v) for v in current_uuid.uuid])
            publish_gate(ready,dict(state='running',token=token,detail=f'第{i+1}/4段：目标{target/1000:+g}°，最高100°/s'+'；异常按急停'))
            result_future=handle.get_result_async()
            while not result_future.done() and time.monotonic()-began<25:
                spin(.05)
                if result_future.done():break
                assert time.monotonic()-(feedback_at or began)<(.7 if feedback_at else 2),'Active goal feedback stale/missing'
                checkpoint('running');samples.append(dict(at=time.monotonic(),states={k:v[1] for k,v in latest.items()}))
            response=wait(result_future);result=response.result
            assert response.status==GoalStatus.STATUS_SUCCEEDED,f'Terminal status {response.status}'
            assert result.action_id==g.action_id and result.outcome==2 and result.reason==0
            assert result.homed and result.position_valid and result.stopped_confirmed and result.holding_verified
            assert feedback_at is not None,'No Action feedback received'
            assert abs(circular_error_mdeg(result.final_angle_mdeg,target))<=3000,'Final orientation error >3deg'
            speed=speed_window.qualify()
            event('terminal',status=response.status,result=convert(result),travel_mdeg=progress.travel,speed=speed)
            # Stop checking live Action feedback after terminal; it normally stops.
            goal_sent=False;hold(5 if i==len(TARGETS)-1 else 1)
            results.append(dict(target_mdeg=target,result=convert(result),travel_mdeg=progress.travel,speed=speed));save()
        passed=True;checkpoint('done');publish_gate(ready,dict(state='done',token=token,detail='100°/s四段定位、高速段及保持遥测通过；等待现场确认'))
        event('group_passed',count=len(results))
    except BaseException as exc:
        error=type(exc).__name__+': '+str(exc);event('aborted_no_retry',error=error)
        if goal_sent and not cancel_sent and (result_future is None or not result_future.done()):
            cancel_sent=True
            try:
                request=CancelGoal.Request();request.goal_info.goal_id=current_uuid
                reply=wait(cancel_client.call_async(request),check=False)
                event('cleanup_cancel',code=reply.return_code,count=len(reply.goals_canceling))
                if handle is not None and handle.accepted:
                    if result_future is None:result_future=handle.get_result_async()
                    terminal=wait(result_future,seconds=8,check=False);event('cleanup_terminal',status=terminal.status,result=convert(terminal.result))
            except BaseException as cleanup:event('cleanup_failed_use_estop',error=str(cleanup))
        checkpoint('failed');publish_gate(ready,dict(state='aborted',token='',detail=error))
    finally:
        save()
        if node is not None:node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
    if not passed:raise SystemExit(1)
if __name__=='__main__':main()
