"""One local click starts one fixed EMPTY-LOAD Lift group. No auto retries.
Never sends wheel/rotation commands, clears safety latches or changes firmware.
"""

# Resolve both the grouped repository layout and flat exported tool bundles.
from pathlib import Path as _AMR_ToolPath
import sys as _AMR_tool_sys
_AMR_TOOLS_DIR = _AMR_ToolPath(__file__).resolve().parent
if (_AMR_TOOLS_DIR.parent / '_tool_entry.py').is_file():
    _AMR_TOOLS_DIR = _AMR_TOOLS_DIR.parent
if str(_AMR_TOOLS_DIR) not in _AMR_tool_sys.path:
    _AMR_tool_sys.path.insert(0, str(_AMR_TOOLS_DIR))

import argparse,json,secrets,time,uuid,traceback
from pathlib import Path
import rclpy
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_sensor_data
from rosidl_runtime_py.convert import message_to_ordereddict as convert
from amr_msgs.action import Lift
from amr_msgs.msg import SystemStatus, SafetyState, MechanismState, BatteryState
from action_msgs.srv import CancelGoal
from unique_identifier_msgs.msg import UUID
from lift_extended_guard import check_extended_states,failure_details
from lift_extended_plan import plan,check_result,check_endpoint_limit
from lift_idle_gate import IdleGate
from lift_estop_bench import check_estop_states,observe_estop,check_estop_result,check_estop_hold
from lift_agent_drop_bench import read_armed,read_status,check_midtravel

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--group',choices=['limit-agent-drop','limit-estop','limit-home','limit-roundtrip','map-home','map35','map65','map-return35','map-resume65','map-speed10','map-cancel10','travel','travel-resume','measure20','measure35','measure50','measure-home','speed5','speed10','mid-home','cancel5','cancel10'],required=True)
    p.add_argument('--first-id',type=int,required=True)
    p.add_argument('--ready-file',required=True);p.add_argument('--start-file',required=True)
    p.add_argument('--out',required=True);p.add_argument('--dry-run',action='store_true')
    p.add_argument('--controller-file');p.add_argument('--drop-file')
    args=p.parse_args();steps=plan(args.group)
    if not 0 < args.first_id < 2**32-len(steps):p.error('Invalid business ID range')
    def make_goal(step,index):
        return Lift.Goal(operation=0 if step.home else 1,action_id=args.first_id+index,
            valid_for_ms=1000,target_height_mm=step.target_mm,
            max_speed_um_s=step.speed_um_s,execution_timeout_ms=step.timeout_ms)
    if args.dry_run:
        from rclpy.serialization import serialize_message,deserialize_message
        for i,step in enumerate(steps):
            goal=make_goal(step,i);copy=deserialize_message(serialize_message(goal),Lift.Goal)
            assert convert(copy)==convert(goal)
        print(f'PASS: {args.group}, {len(steps)} actual Humble goals serialized; no node or command')
        return
    if args.group=='limit-agent-drop' and not (args.controller_file and args.drop_file):
        p.error('Agent-drop requires separate armed controller and fresh request path')
    if args.drop_file and Path(args.drop_file).exists():p.error('Drop request already exists')
    ready,start,out=[Path(value) for value in (args.ready_file,args.start_file,args.out)]
    if any(path.exists() for path in (ready,start,out)):p.error('Fresh unique gate/output paths required')
    out.parent.mkdir(parents=True,exist_ok=True)
    rclpy.init();node=rclpy.create_node('lift_extended_empty_load_client')
    client=ActionClient(node,Lift,'lift');cancel_client=node.create_client(CancelGoal,'lift/_action/cancel_goal')
    latest,events,samples,feedback,subs={},[],[],[],[]
    handle=None;pending=None;result_future=None;current_uuid=None;goal_sent=False;cancel_sent=False
    active_step=None;active_id=None;error=None;token=secrets.token_hex(16)
    handed_off=False
    def event(name,**data):
        row=dict(event=name,at=time.monotonic(),**data);events.append(row);print(json.dumps(row),flush=True)
    def gate(state,detail):
        temp=ready.with_suffix('.tmp')
        temp.write_text(json.dumps(dict(state=state,token=token,detail=detail),ensure_ascii=False),encoding='utf-8')
        for retry in range(10):
            try:temp.replace(ready);return
            except PermissionError:
                if retry==9:raise
                time.sleep(.005)
    for name,kind in [('drive',SystemStatus),('safety',SafetyState),('mechanism',MechanismState),('battery',BatteryState),('system',SystemStatus)]:
        topic={'drive':'system_status','safety':'safety_state','mechanism':'mechanism_state','battery':'battery_state','system':'system_status'}[name]
        def receive(msg,name=name):latest[name]=(time.monotonic(),convert(msg))
        subs.append(node.create_subscription(kind,topic,receive,qos_profile_sensor_data))
    def guard(stationary=False,need_home=False):
        if args.group=='limit-agent-drop':read_armed(args.controller_file)
        if active_step is not None and active_step.physical_estop:
            # Action feedback ends with the terminal response. The subsequent
            # hold observation requires live state topics, not more feedback.
            feedback_id=active_id if result_future is None or not result_future.done() else None
            check_estop_states(latest,time.monotonic(),feedback_id,feedback)
            return
        check_extended_states(latest,time.monotonic(),stationary,need_home,
                              active_id if active_step is not None else None,feedback,
                              height_bounds=(-10,82) if args.group.startswith('limit-') else (-1,67))
    def spin(seconds,checked=True):
        end=time.monotonic()+seconds
        while time.monotonic()<end:
            rclpy.spin_once(node,timeout_sec=.02)
            if checked:guard()
    def wait(future,seconds=5,checked=True):
        end=time.monotonic()+seconds
        while not future.done() and time.monotonic()<end:
            rclpy.spin_once(node,timeout_sec=.02)
            if checked:guard()
        assert future.done() and future.exception() is None,'Action RPC timeout/failure'
        return future.result()
    def cancel_once():
        nonlocal cancel_sent
        if handed_off:return  # Never issue commands or retry old goals after handoff.
        if not goal_sent or cancel_sent or (result_future is not None and result_future.done()):return
        if handle is not None and not handle.accepted:return
        cancel_sent=True
        if handle is not None and handle.accepted:future=handle.cancel_goal_async()
        else:
            request=CancelGoal.Request();request.goal_info.goal_id=current_uuid
            future=cancel_client.call_async(request)
        reply=wait(future,checked=False)
        event('cancel_response',count=len(reply.goals_canceling),code=reply.return_code)
        assert len(reply.goals_canceling)==1,'Cancel failed; use physical ESTOP'
    def save():
        out.write_text(json.dumps(dict(group=args.group,events=events,feedback=feedback,samples=samples,error=error),ensure_ascii=False,indent=2)+'\n',encoding='utf-8')
    try:
        assert client.wait_for_server(timeout_sec=15) and cancel_client.wait_for_service(timeout_sec=5)
        spin(3,checked=False)
        end=time.monotonic()+600;clicked=False
        idle=IdleGate();token=idle.token
        summary=' → '.join('HOME' if s.home else f'{s.target_mm}mm/{s.speed_um_s/1000:g}mm/s' for s in steps)
        while time.monotonic()<end:
            idle_error=None
            try:guard(stationary=True,need_home=not steps[0].home)
            except AssertionError as exc:idle_error=str(exc)
            stable=idle.update(idle_error is None,time.monotonic());token=idle.token
            if not stable:
                # No goal was sent. Invalidate any old click and disable the UI;
                # recovery only restores readiness, never resends a goal.
                if start.exists():start.unlink()
                gate('waiting',idle_error or '只读预检连续稳定确认中，尚未发送动作')
                spin(.1,checked=False);continue
            gate('ready',summary)
            if start.exists():
                request=json.loads(start.read_text(encoding='utf-8'))
                age=time.time()-start.stat().st_mtime
                if not idle.accepts(request,age,time.monotonic()):
                    start.unlink();idle.update(False,time.monotonic());token=idle.token
                    gate('waiting','旧点击已作废，请在预检恢复后重新点击')
                    spin(.1,checked=False);continue
                clicked=True;break
            spin(.1,checked=False)
        assert clicked,'Local start timed out; no goal sent'
        for index,step in enumerate(steps):
            # Admission remains the normal strict guard. Expected safety is
            # tolerated only after this particular motion goal is admitted.
            active_step=None;active_id=args.first_id+index
            guard(stationary=True,need_home=not step.home)
            if step.physical_estop:
                gate('running','回零完成，3秒后向上运动；看到“现在按急停”再按')
                spin(3);guard(stationary=True,need_home=True)
            if step.agent_drop:
                gate('running','回零完成，3秒后向上；中段自动终止Agent，异常按急停')
                spin(3);guard(stationary=True,need_home=True)
            baseline_height=latest['mechanism'][1]['lift_position_mm']
            active_step=step
            goal=make_goal(step,index);goal.stamp=node.get_clock().now().to_msg()
            current_uuid=UUID(uuid=list(uuid.uuid4().bytes))
            handle=None;pending=None;result_future=None;goal_sent=False;cancel_sent=False
            def on_feedback(msg,action_id=active_id):
                data=convert(msg.feedback)
                assert data['action_id']==action_id,'Unexpected goal feedback'
                feedback.append(dict(at=time.monotonic(),action_id=action_id,data=data))
            pending=client.send_goal_async(goal,feedback_callback=on_feedback,goal_uuid=current_uuid)
            goal_sent=True;handle=wait(pending);assert handle.accepted,'Goal rejected; no retry'
            event('accepted',action_id=active_id,goal=convert(goal),uuid=[int(v) for v in current_uuid.uuid])
            gate('running',f'{index+1}/{len(steps)}：'+('HOME' if step.home else f'{step.target_mm}mm，{step.speed_um_s/1000:g}mm/s'))
            result_future=handle.get_result_async();began=time.monotonic()
            moving_seen=False;pressed_seen=False;prompted=False
            while not result_future.done() and time.monotonic()-began < step.timeout_ms/1000+5:
                spin(.05);samples.append(dict(at=time.monotonic(),states={k:v[1] for k,v in latest.items()}))
                if step.agent_drop and time.monotonic()-began>=5.2:
                    controller=read_armed(args.controller_file)
                    states={k:v[1] for k,v in latest.items()};check_midtravel(states)
                    request=dict(kind='lift_drop_requested',trial_token=controller['trial_token'],
                        monotonic=time.monotonic(),action_id=active_id,
                        goal_uuid=[int(v) for v in current_uuid.uuid],states=states)
                    # From this point an external kill can happen. Even on an
                    # ambiguous timeout/error, never transmit Cancel or a new Goal.
                    handed_off=True
                    drop=Path(args.drop_file);tmp=drop.with_suffix('.tmp')
                    tmp.write_text(json.dumps(request,ensure_ascii=False),encoding='utf-8');tmp.replace(drop)
                    event('agent_drop_handed_off',request=request);save()
                    gate('running','已请求终止Agent；等待独立停车记录，不再发送动作')
                    deadline=time.monotonic()+15
                    while time.monotonic()<deadline:
                        spin(.05,checked=False)
                        current=read_status(args.controller_file)
                        assert current['trial_token']==controller['trial_token'],'Controller trial changed'
                        assert current['state']!='failed',current.get('error','Drop controller failed')
                        if current['state'] in ('dropped','finished'):
                            event('agent_exit_acknowledged',controller=current)
                            gate('done','Agent已退出；等待独立UDP与只读重连，不自动恢复运动')
                            save();return
                    raise AssertionError('Agent exit unconfirmed; no commands/retry after handoff')
                if step.physical_estop:
                    before=pressed_seen
                    moving_seen,pressed_seen=observe_estop(latest,baseline_height,moving_seen,pressed_seen)
                    if pressed_seen and not before:
                        event('physical_estop_observed',moving_seen=moving_seen,
                              safety=latest['safety'][1],mechanism=latest['mechanism'][1])
                        gate('running','急停已检测，保持按下；正在核对停车与保持')
                    elapsed=time.monotonic()-began
                    if not pressed_seen and elapsed>=5.2 and not prompted:
                        prompted=True;gate('running','现在按下急停并保持')
                    if not pressed_seen and elapsed>=8:
                        event('physical_estop_not_observed_canceling',elapsed=elapsed)
                        cancel_once()
                        raise AssertionError('8秒内未观测到物理急停；已请求Cancel，不自动重试')
                if step.cancel and time.monotonic()-began>=step.cancel_after_seconds:cancel_once()
            result=wait(result_future);data=convert(result.result)
            event('terminal',action_id=active_id,status=result.status,result=data)
            assert data['action_id']==active_id
            if step.physical_estop:
                # DDS result and safety topics can arrive in either order.
                # This is only a bounded read-only evidence wait, never resend.
                until=time.monotonic()+.5
                while not pressed_seen and time.monotonic()<until:
                    spin(.05)
                    moving_seen,pressed_seen=observe_estop(latest,baseline_height,moving_seen,pressed_seen)
                check_estop_result(result.status,data,moving_seen,pressed_seen)
            else:
                check_result(step,result.status,data)
                active_step=None
            if step.endpoint:
                # Result can arrive before the next 20Hz safety sample. Wait
                # briefly for consistent readonly evidence; never resend Goal.
                end=time.monotonic()+1
                while time.monotonic()<end:
                    spin(.05)
                    try:check_endpoint_limit(step,latest['safety'][1]);break
                    except AssertionError:pass
                check_endpoint_limit(step,latest['safety'][1])
            # MCU terminal result already proves stop/hold. Observe stability without a new goal.
            for _ in range(step.hold_seconds*10):
                spin(.1)
                if step.physical_estop:check_estop_hold(latest)
                else:guard(stationary=True,need_home=True)
                samples.append(dict(at=time.monotonic(),states={k:v[1] for k,v in latest.items()}))
            active_step=None
            save()
        gate('done','本组完成、已停车；等待下一组或尺量，不自动提高速度')
        event('group_passed',goals=len(steps));save()
    except Exception as exc:
        details=failure_details(exc,latest,time.monotonic(),active_id)
        error=details['error'];event('aborted',**details,traceback=traceback.format_exc())
        try:
            cancel_once()
            if handle is None and pending is not None and pending.done():handle=pending.result()
            if not handed_off and handle is not None and handle.accepted:
                if result_future is None:result_future=handle.get_result_async()
                result=wait(result_future,seconds=8,checked=False)
                event('cleanup_terminal',status=result.status,result=convert(result.result))
        except Exception as cleanup:event('cleanup_failed_use_estop',error=str(cleanup))
        gate('aborted',error)
    finally:
        save();node.destroy_node();rclpy.shutdown()
    if error:raise SystemExit(1)

if __name__=='__main__':main()
