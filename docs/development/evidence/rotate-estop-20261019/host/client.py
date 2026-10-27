"""One locally gated +270deg/30deg_s goal, physical ESTOP, no retries."""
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
from guard import states,transition_allowed

def goal():return Rotate.Goal(operation=1,action_id=2301,valid_for_ms=1000,
    target_angle_mdeg=270000,max_speed_mdeg_s=30000,execution_timeout_ms=20000)

def main():
    p=argparse.ArgumentParser(description=__doc__)
    for n in ('out','ready-file','start-file','status-file'):p.add_argument('--'+n)
    p.add_argument('--dry-run',action='store_true');args=p.parse_args()
    if args.dry_run:
        from rclpy.serialization import serialize_message,deserialize_message
        g=deserialize_message(serialize_message(goal()),Rotate.Goal)
        assert g.target_angle_mdeg==270000 and g.max_speed_mdeg_s==30000
        assert len(serialize_message(Rotate.Impl.SendGoalService.Request(goal_id=UUID(uuid=list(uuid.uuid4().bytes)),goal=g)))<1200
        print('PASS: Humble goal/SendGoal serialization; no node or commands');return
    assert all((args.out,args.ready_file,args.start_file,args.status_file))
    out,ready,start,status=map(Path,(args.out,args.ready_file,args.start_file,args.status_file))
    assert not any(x.exists() for x in (out,ready,start,status)),'Fresh files required'
    latest={};events=[];samples=[];feedback=[];subs=[];result=None
    sent=False;cancel_sent=False;moving_seen=False;estop_at=None;bad_at=None;bad_stamp=None
    feedback_at=None;feedback_fault=False;progress=None;node=None;handle=None;result_future=None;gid=None
    passed=False;error=None;token=secrets.token_hex(16);stage='checking'
    def event(name,**fields):
        row=dict(event=name,wall_time=time.time(),**fields);events.append(row);print(json.dumps(row),flush=True)
    def checkpoint():publish_gate(status,dict(state=stage,wall_time=time.time(),error=error,
        moving_seen=moving_seen,estop_observed=estop_at is not None,last_states={k:v[1] for k,v in latest.items()}))
    def invalid(stamp):
        nonlocal bad_at,bad_stamp
        if bad_at is None:bad_at=time.monotonic();bad_stamp=stamp
    def guard(stationary=False):
        nonlocal estop_at
        now=time.monotonic();pressed=bool(latest.get('safety',(0,{}))[1].get('di_bits',0)&0x80)
        transition=False
        if not pressed and bad_at is not None:transition=transition_allowed(latest,now,bad_at,bad_stamp)
        pressed=states(latest,now,armed=(sent or estop_at is not None) and moving_seen,stationary=stationary,transition=transition)
        assert not feedback_fault,'Hardware fault feedback'
        if pressed and estop_at is None:
            estop_at=now;event('physical_estop_observed',travel_mdeg=progress.travel,safety=latest['safety'][1])
        if estop_at is not None:assert pressed,'Keep physical ESTOP held until notified'
    def pump(seconds=.05,check=True):
        until=time.monotonic()+seconds
        while time.monotonic()<until:rclpy.spin_once(node,timeout_sec=.01)
        if check:guard()
        checkpoint()
    def wait(future,seconds=5,check=True):
        until=time.monotonic()+seconds
        while not future.done() and time.monotonic()<until:pump(check=check)
        assert future.done() and future.exception() is None,'Action RPC deadline/failure'
        return future.result()
    def receive_feedback(message):
        nonlocal feedback_at,feedback_fault
        if not sent or message.feedback.action_id!=2301:return
        data=convert(message.feedback);feedback.append(dict(at=time.monotonic(),data=data));feedback_at=time.monotonic()
        feedback_fault=feedback_fault or bool(data['faults'])
        if not data['homed'] or not data['position_valid']:invalid(data['uptime_ms'])
    try:
        rclpy.init();node=rclpy.create_node('rotate_physical_estop_client')
        for name,kind,topic in [('drive',SystemStatus,'system_status'),('system',SystemStatus,'system_status'),
            ('safety',SafetyState,'safety_state'),('mechanism',MechanismState,'mechanism_state'),('battery',BatteryState,'battery_state')]:
            def receive(msg,name=name):
                latest[name]=(time.monotonic(),convert(msg))
                if name=='mechanism' and sent and estop_at is None:
                    if msg.rotate_homed and msg.rotate_valid:
                        progress.observe(mrad_to_mdeg(msg.rotate_position_mrad),msg.uptime_ms/1000)
                    else:invalid(msg.uptime_ms)
            subs.append(node.create_subscription(kind,topic,receive,qos_profile_sensor_data))
        client=ActionClient(node,Rotate,'rotate');cancel_client=node.create_client(CancelGoal,'rotate/_action/cancel_goal')
        assert client.wait_for_server(timeout_sec=15) and cancel_client.wait_for_service(timeout_sec=5)
        deadline=time.monotonic()+20
        while len(latest)<5 and time.monotonic()<deadline:pump(check=False)
        guard(stationary=True)
        angle=mrad_to_mdeg(latest['mechanism'][1]['rotate_position_mrad'])
        assert abs(circular_error_mdeg(angle,0))<=3000,'HOME center required'
        stage='ready';event('preflight_ready_no_goal');deadline=time.monotonic()+600
        while time.monotonic()<deadline:
            guard(stationary=True);checkpoint()
            publish_gate(ready,dict(state='ready',token=token,detail='30°/s逆时针；运动提示后按住急停，未按时最多8秒取消'))
            if start.exists():
                assert json.loads(start.read_text(encoding='utf-8'))==dict(token=token,action='start')
                assert 0<=time.time()-start.stat().st_mtime<2;break
            pump(.1)
        else:raise AssertionError('Local start timed out; no goal sent')
        guard(stationary=True);angle=mrad_to_mdeg(latest['mechanism'][1]['rotate_position_mrad'])
        progress=PositionProgress(angle,latest['mechanism'][1]['uptime_ms']/1000,position_route_mdeg(angle,270000))
        g=goal();g.stamp=node.get_clock().now().to_msg();gid=UUID(uuid=list(uuid.uuid4().bytes))
        sent=True;stage='running';began=time.monotonic()
        pending=client.send_goal_async(g,feedback_callback=receive_feedback,goal_uuid=gid)
        handle=wait(pending);assert handle.accepted,'Goal rejected; no retry'
        event('accepted',uuid=[int(x) for x in gid.uuid]);result_future=handle.get_result_async()
        publish_gate(ready,dict(state='running',token=token,detail='正在起步；看到“现在按急停”后按住按钮'))
        while not result_future.done():
            pump()
            if progress.travel>=5000 and not moving_seen:
                assert latest['mechanism'][1]['rotate_state'] in (2,3),'Motion not observed'
                moving_seen=True;event('motion_observed_cue',travel_mdeg=progress.travel)
                publish_gate(ready,dict(state='estop_cue',token=token,detail='现在按急停，并保持按下！'))
            if result_future.done():break
            assert time.monotonic()-(feedback_at or began)<(.7 if feedback_at else 2),'Action feedback stale/missing'
            if estop_at is None:assert time.monotonic()-began<8,'No physical ESTOP within 8 seconds'
            else:assert time.monotonic()-estop_at<8,'ESTOP terminal deadline'
        response=wait(result_future);result=convert(response.result)
        assert moving_seen and estop_at is not None,'No verified motion-to-ESTOP event'
        assert response.status==6 and result['action_id']==2301 and result['outcome']==4 and result['reason']==3
        assert not result['homed'] and not result['position_valid']
        assert result['stopped_confirmed'] and result['holding_verified']
        event('safety_terminal',status=response.status,result=result);sent=False;stage='holding'
        publish_gate(ready,dict(state='holding',token=token,detail='急停已检测，正在检查停车保持；继续按住急停'))
        until=time.monotonic()+5
        while time.monotonic()<until:
            pump();guard(stationary=True);samples.append(dict(at=time.monotonic(),states={k:v[1] for k,v in latest.items()}))
        passed=True;stage='done';event('estop_and_hold_passed')
        publish_gate(ready,dict(state='done',token=token,detail='运动急停及保持遥测通过；继续按住，等待聊天通知'))
    except BaseException as exc:
        error=type(exc).__name__+': '+str(exc);event('aborted_no_retry',error=error)
        if sent and not cancel_sent and (result_future is None or not result_future.done()):
            cancel_sent=True
            try:
                request=CancelGoal.Request();request.goal_info.goal_id=gid
                reply=wait(cancel_client.call_async(request),check=False);event('cleanup_cancel',code=reply.return_code,count=len(reply.goals_canceling))
                if handle is not None and handle.accepted:
                    if result_future is None:result_future=handle.get_result_async()
                    terminal=wait(result_future,seconds=8,check=False);event('cleanup_terminal',status=terminal.status,result=convert(terminal.result))
            except BaseException as cleanup:event('cleanup_failed_use_estop',error=str(cleanup))
        stage='failed';publish_gate(ready,dict(state='aborted',token='',detail=error+'；请按住物理急停'))
    finally:
        checkpoint()
        out.write_text(json.dumps(dict(passed=passed,error=error,events=events,result=result,feedback=feedback,samples=samples),ensure_ascii=False,indent=2)+'\n',encoding='utf-8')
        if node is not None:node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
    if not passed:raise SystemExit(1)
if __name__=='__main__':main()
