"""Run the actual client with simulated ROS/files/clock, never a ROS network."""
import contextlib,importlib.util,io,json,os,sys,tempfile,types,unittest
from pathlib import Path
from unittest.mock import patch
tools_dir=Path(__file__).resolve().parents[1]/'tools'
sys.path.insert(0,str(tools_dir))
from lift_agent_drop_bench import read_armed
NS=types.SimpleNamespace

def convert(value):
    if isinstance(value,dict):return {k:convert(v) for k,v in value.items()}
    if isinstance(value,(list,tuple)):return [convert(v) for v in value]
    if hasattr(value,'__dict__'):return convert(vars(value))
    return value

class Clock:
    value=100.
    def monotonic(self):return self.value
    def time(self):return 1792119000+self.value
    def sleep(self,seconds):self.value+=max(seconds,.001)

class Trial:
    def __init__(self,folder,mode):
        self.folder=folder;self.mode=mode;self.clock=Clock();self.subs=[];self.calls=[]
        self.token='t'*32;self.home=False;self.motion=False;self.motion_at=0.;self.canceled=False
        self.goal=None;self.feedback=None
        self.controller=folder/'controller.json';self.drop=folder/'drop.json'
        self.ready=folder/'ready.json';self.start=folder/'start.json';self.out=folder/'out.json'
        self.controller.write_text(json.dumps(dict(state='armed',trial_token=self.token,monotonic=self.clock.monotonic())))
    def record(self,kind):self.calls.append((kind,self.drop.exists()))
    def spin(self,node,timeout_sec=.02):
        self.clock.sleep(timeout_sec)
        handed=self.drop.exists()
        elapsed=self.clock.monotonic()-self.motion_at
        state='armed'
        if handed and self.mode in ('dropped','failed'):state=self.mode
        if self.mode=='lost_before_handoff' and self.motion and elapsed>1.5:state='failed'
        self.controller.write_text(json.dumps(dict(state=state,trial_token=self.token,monotonic=self.clock.monotonic())))
        if self.ready.exists() and not self.start.exists():
            gate=json.loads(self.ready.read_text())
            if gate['state']=='ready':
                self.start.write_text(json.dumps(dict(token=gate['token'],action='start')))
                os.utime(self.start,(self.clock.time(),self.clock.time()))
        height=min(30,int(max(0,elapsed)*5)) if self.motion and not self.canceled else 0
        states=dict(system_status=dict(velocity_valid=True,left_mm_s=0,right_mm_s=0,
            agent_online=True,health_valid=True,watchdog_unhealthy_count=0),
            safety_state=dict(data_valid=True,di_bits=4,safety_latches=0),
            mechanism_state=dict(lift_status_valid=True,rotate_status_valid=True,rotate_state=1,rotate_valid=False,
                lift_fault_code=0,rotate_fault_code=0,limit_valid_bits=3,lift_valid=self.home,
                lift_homed=self.home,lift_position_mm=height,lift_state=2 if self.motion and not self.canceled else 1,limit_bits=0),
            battery_state=dict(data_valid=True,bms_online=True,charging=False))
        for topic,callback in self.subs:callback(NS(**states[topic]))
        if self.feedback and self.motion and not self.canceled:
            self.feedback(NS(feedback=NS(action_id=self.goal.action_id,height_um=height*1000)))
    def node(self):
        trial=self
        class Node:
            def create_subscription(self,kind,topic,callback,qos):trial.subs.append((topic,callback));return callback
            def create_client(self,*args):return NS(wait_for_service=lambda **kw:True)
            def get_clock(self):return NS(now=lambda:NS(to_msg=lambda:NS(sec=1792119000,nanosec=0)))
            def destroy_node(self):pass
        return Node()
    def action_client(self,*args):
        trial=self
        class Future:
            def __init__(self,value=None,dynamic=False):self.value=value;self.dynamic=dynamic
            def done(self):return not self.dynamic or trial.canceled
            def exception(self):return None
            def result(self):return result_for(trial.goal,True) if self.dynamic else self.value
        def result_for(goal,cancel=False):
            return NS(status=5 if cancel else 4,result=NS(action_id=goal.action_id,
                outcome=3 if cancel else 2,reason=0,stopped_confirmed=True,holding_verified=True,
                homed=True,position_valid=True,final_height_um=0))
        class Handle:
            accepted=True
            def __init__(self,goal):self.goal=goal
            def get_result_async(self):
                trial.record('get_result')
                return Future(dynamic=True) if self.goal.operation==1 else Future(result_for(self.goal))
            def cancel_goal_async(self):
                trial.record('cancel');trial.canceled=True
                return Future(NS(goals_canceling=[1],return_code=0))
        class Client:
            def wait_for_server(self,**kw):return True
            def send_goal_async(self,goal,feedback_callback=None,**kw):
                trial.record('goal');trial.goal=goal
                if goal.operation==0:trial.home=True
                else:trial.motion=True;trial.motion_at=trial.clock.monotonic();trial.feedback=feedback_callback
                return Future(Handle(goal))
        return Client()
    def run(self):
        class Message:
            def __init__(self,**kw):self.__dict__.update(kw)
        modules={
            'rclpy':NS(init=lambda:None,create_node=lambda name:self.node(),spin_once=self.spin,shutdown=lambda:None),
            'rclpy.action':NS(ActionClient=self.action_client),'rclpy.qos':NS(qos_profile_sensor_data=None),
            'rosidl_runtime_py.convert':NS(message_to_ordereddict=convert),
            'amr_msgs.action':NS(Lift=NS(Goal=Message)),
            'amr_msgs.msg':NS(SystemStatus=Message,SafetyState=Message,MechanismState=Message,BatteryState=Message),
            'action_msgs.srv':NS(CancelGoal=NS(Request=Message)),
            'unique_identifier_msgs.msg':NS(UUID=Message)}
        argv=['client','--group','limit-agent-drop','--first-id','1301','--ready-file',str(self.ready),
              '--start-file',str(self.start),'--out',str(self.out),'--controller-file',str(self.controller),
              '--drop-file',str(self.drop)]
        with patch.dict(sys.modules,modules),patch.object(sys,'argv',argv),contextlib.redirect_stdout(io.StringIO()):
            spec=importlib.util.spec_from_file_location('lift_drop_client_under_test',tools_dir/'lift_extended_commission.py')
            module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
            module.time=self.clock;module.read_armed=lambda path:read_armed(path,self.clock.monotonic())
            try:module.main()
            except SystemExit as exc:
                if exc.code!=1:raise
        return json.loads(self.out.read_text())

class DropLifecycleTests(unittest.TestCase):
    def execute(self,mode):
        with tempfile.TemporaryDirectory() as temp:
            trial=Trial(Path(temp),mode);result=trial.run();return trial.calls,result
    def test_acknowledged_exit_never_sends_after_handoff(self):
        calls,result=self.execute('dropped');self.assertIsNone(result['error'])
        self.assertEqual([k for k,_ in calls].count('goal'),2)
        self.assertFalse(any(after for _,after in calls))
        self.assertIn('agent_exit_acknowledged',[e['event'] for e in result['events']])
        self.assertNotIn('group_passed',[e['event'] for e in result['events']])
    def test_controller_failure_after_handoff_never_cancels(self):
        calls,result=self.execute('failed');self.assertIsNotNone(result['error'])
        self.assertEqual([k for k,_ in calls].count('goal'),2)
        self.assertIn('agent_drop_handed_off',[e['event'] for e in result['events']])
        self.assertFalse(any(after for _,after in calls));self.assertNotIn('cancel',[k for k,_ in calls])
    def test_unknown_exit_after_handoff_never_cancels_or_retries(self):
        calls,result=self.execute('no_ack');self.assertIn('exit unconfirmed',result['error'])
        self.assertFalse(any(after for _,after in calls));self.assertEqual([k for k,_ in calls].count('goal'),2)
    def test_pre_handoff_failure_still_requests_cancel_once(self):
        calls,result=self.execute('lost_before_handoff');self.assertIsNotNone(result['error'])
        self.assertEqual([k for k,_ in calls].count('cancel'),1)
        self.assertFalse(any(after for _,after in calls))

if __name__=='__main__':unittest.main()
