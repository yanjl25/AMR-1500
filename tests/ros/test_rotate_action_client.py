"""Host-only standard ActionClient against the actual STM32 ROS endpoint source.
ROS domain 81 / localhost; harness only, no MCU or micro-ROS Agent involved.
"""
import argparse
import json
import subprocess
import time
from pathlib import Path
import rclpy
from rclpy.action import ActionClient
from amr_msgs.action import Rotate
from action_msgs.srv import CancelGoal
from action_msgs.msg import GoalStatus
from unique_identifier_msgs.msg import UUID
from std_srvs.srv import Trigger

def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--library',required=True)
    parser.add_argument('--out',required=True)
    args=parser.parse_args()
    rclpy.init();node=rclpy.create_node('rotate_contract_client')
    client=ActionClient(node,Rotate,'rotate');events=[]
    def wait(future,timeout=5):
        rclpy.spin_until_future_complete(node,future,timeout_sec=timeout)
        assert future.done(),'ROS request timed out'
        assert future.exception() is None,future.exception()
        return future.result()
    def goal(seq,operation=0,target=0):
        g=Rotate.Goal();g.operation=operation;g.action_id=seq
        g.stamp=node.get_clock().now().to_msg();g.valid_for_ms=1000
        g.target_angle_mdeg=target;g.max_speed_mdeg_s=100000;g.execution_timeout_ms=60000
        return g
    def event(name,**fields):
        events.append(dict(test=name,**fields));print(json.dumps(events[-1]),flush=True)
    server=None
    provider=str(Path(__file__).with_name('rotate_contract_provider.py'))
    library=args.library
    try:
        server=subprocess.Popen(['python3',provider,'--library',library])
        assert client.wait_for_server(timeout_sec=10),'Standard Action discovery failed'
        control=node.create_client(Trigger,'control_rpc')
        assert control.wait_for_service(timeout_sec=5)
        assert wait(control.call_async(Trigger.Request())).success
        print('Pure Python control RPC passed',flush=True)
        result_client=node.create_client(Rotate.Impl.GetResultService,'rotate/_action/get_result')
        cancel_client=node.create_client(CancelGoal,'rotate/_action/cancel_goal')
        assert result_client.wait_for_service(timeout_sec=5) and cancel_client.wait_for_service(timeout_sec=5)
        unknown=Rotate.Impl.GetResultService.Request();unknown.goal_id=UUID(uuid=[91]*16)
        assert wait(result_client.call_async(unknown)).status==GoalStatus.STATUS_UNKNOWN
        cancel=CancelGoal.Request();cancel.goal_info.goal_id=unknown.goal_id
        assert wait(cancel_client.call_async(cancel)).return_code==CancelGoal.Response.ERROR_UNKNOWN_GOAL_ID
        event('unknown_result_and_cancel')
        rejected=wait(client.send_goal_async(goal(1)))
        assert not rejected.accepted;event('uncommissioned_goal_rejected',accepted=False)
        server.terminate();assert server.wait(timeout=5)==0;server=None
        time.sleep(0.5)
        server=subprocess.Popen(['python3',provider,'--library',library,'--ready'])
        time.sleep(1)
        assert client.wait_for_server(timeout_sec=10)
        future_goal=goal(1);future_goal.stamp.sec+=5
        assert not wait(client.send_goal_async(future_goal)).accepted
        old=goal(1);old.stamp.sec-=10
        assert not wait(client.send_goal_async(old)).accepted
        event('future_and_old_session_rejected')
        feedback=[]
        home_goal=goal(1)
        home=wait(client.send_goal_async(home_goal,feedback_callback=lambda f:feedback.append(f)))
        assert home.accepted
        busy=wait(client.send_goal_async(goal(2)))
        assert not busy.accepted
        result=wait(home.get_result_async())
        assert result.status==GoalStatus.STATUS_SUCCEEDED and result.result.homed
        assert result.result.action_id==1 and result.result.stopped_confirmed and result.result.holding_verified
        assert feedback,'Feedback path missing'
        event('home_feedback_busy_and_result',feedback=len(feedback),status=result.status)
        cached=Rotate.Impl.GetResultService.Request();cached.goal_id=home.goal_id
        repeat=wait(result_client.call_async(cached))
        assert repeat.status==result.status and repeat.result.action_id==1
        duplicate=Rotate.Impl.SendGoalService.Request();duplicate.goal_id=home.goal_id;duplicate.goal=home_goal
        goal_client=node.create_client(Rotate.Impl.SendGoalService,'rotate/_action/send_goal')
        assert goal_client.wait_for_service(timeout_sec=5)
        assert wait(goal_client.call_async(duplicate)).accepted
        duplicate.goal.max_speed_mdeg_s=1000
        assert not wait(goal_client.call_async(duplicate)).accepted
        event('cached_result_and_duplicate_conflict')
        position=wait(client.send_goal_async(goal(2,1,20)))
        assert position.accepted
        pending_result=position.get_result_async()
        canceled=wait(position.cancel_goal_async())
        assert len(canceled.goals_canceling)==1
        assert not pending_result.done(),'Cancel reported complete before simulated stop/hold proof'
        finished=wait(pending_result)
        assert finished.status==GoalStatus.STATUS_CANCELED and finished.result.action_id==2
        assert finished.result.stopped_confirmed and finished.result.holding_verified
        event('standard_cancel_waits_for_stop_and_hold',status=finished.status)
        finished2=wait(result_client.call_async(Rotate.Impl.GetResultService.Request(goal_id=position.goal_id)))
        assert finished2.status==GoalStatus.STATUS_CANCELED
        later=CancelGoal.Request();later.goal_info.goal_id=position.goal_id
        assert wait(cancel_client.call_async(later)).return_code==CancelGoal.Response.ERROR_GOAL_TERMINATED
        event('terminal_cancel_rejected_and_result_retained')
        position_feedback=[]
        completed=wait(client.send_goal_async(goal(3,1,90000),feedback_callback=lambda f:position_feedback.append(f)))
        assert completed.accepted
        positioned=wait(completed.get_result_async())
        assert positioned.status==GoalStatus.STATUS_SUCCEEDED
        assert positioned.result.final_angle_mdeg==90000 and positioned.result.position_valid
        event('position_units_and_succeeded',angle_mdeg=positioned.result.final_angle_mdeg)
        assert position_feedback,'Position feedback missing after delayed mechanism handoff'
        assert all(f.feedback.action_id==3 and f.feedback.homed and f.feedback.position_valid
                   and f.feedback.phase!=1 for f in position_feedback),'New goal received previous action/uninitialized feedback'
        event('queued_position_feedback_matches_runtime',samples=len(position_feedback),
              first_phase=position_feedback[0].feedback.phase,first_homed=position_feedback[0].feedback.homed,
              first_position_valid=position_feedback[0].feedback.position_valid)
        negative=wait(client.send_goal_async(goal(4,1,-90000)))
        assert negative.accepted
        negative_result=wait(negative.get_result_async())
        assert negative_result.status==GoalStatus.STATUS_SUCCEEDED
        assert negative_result.result.final_angle_mdeg==270000
        event('negative_target_wrapped_result',angle_mdeg=negative_result.result.final_angle_mdeg)
    finally:
        if server is not None:
            server.terminate();server.wait(timeout=5)
        Path(args.out).write_text(json.dumps(events,indent=2)+'\n')
        node.destroy_node();rclpy.shutdown()
    print('PASS: native standard ROS Action contract; simulated plant, no board actions',flush=True)

if __name__=='__main__':main()
