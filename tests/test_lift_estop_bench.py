import sys,unittest
from copy import deepcopy
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
from lift_estop_bench import check_estop_states,observe_estop,check_estop_result,check_estop_hold
from lift_extended_guard import check_extended_states
from lift_extended_plan import plan

class EstopBenchTests(unittest.TestCase):
    def setUp(self):
        self.states=dict(drive=dict(velocity_valid=True,left_mm_s=0,right_mm_s=0),
            safety=dict(data_valid=True,safety_latches=0,di_bits=4,blocked_directions=0),
            mechanism=dict(lift_status_valid=True,rotate_status_valid=True,rotate_state=1,
                lift_fault_code=0,rotate_fault_code=0,limit_valid_bits=3,lift_valid=True,
                lift_homed=True,lift_position_mm=20,lift_state=2),
            battery=dict(data_valid=True,bms_online=True,charging=False),
            system=dict(agent_online=True,health_valid=True,watchdog_unhealthy_count=0))
        self.result=dict(outcome=4,reason=3,homed=False,position_valid=False,
                         stopped_confirmed=True,holding_verified=True)
    def latest(self):return {key:(10.,value) for key,value in self.states.items()}
    def press(self):
        self.states['safety'].update(di_bits=0x84,safety_latches=1,blocked_directions=255)
        self.states['mechanism'].update(lift_fault_code=0x8003,lift_valid=False,
                                       lift_homed=False,lift_state=4)
    def test_fixed_plan_home_then_single_bounded_motion(self):
        steps=plan('limit-estop');self.assertEqual(len(steps),2)
        self.assertTrue(steps[0].home);self.assertFalse(steps[0].physical_estop)
        s=steps[1];self.assertTrue(s.physical_estop)
        self.assertEqual((s.target_mm,s.speed_um_s,s.timeout_ms,s.hold_seconds),(72,10000,12000,5))
        self.assertFalse(s.cancel or s.home or s.endpoint)
    def test_confirmed_motion_then_input_then_aborted_and_hold(self):
        moved,pressed=observe_estop(self.latest(),0,False,False)
        self.assertTrue(moved);self.assertFalse(pressed)
        self.press();moved,pressed=observe_estop(self.latest(),0,moved,pressed)
        check_estop_states(self.latest(),10.1)
        check_estop_result(6,self.result,moved,pressed);check_estop_hold(self.latest())
    def test_expected_estop_still_fails_normal_admission(self):
        self.press()
        with self.assertRaisesRegex(AssertionError,'Safety inhibits'):
            check_extended_states(self.latest(),10.1,stationary=True,need_home=True)
    def test_no_pass_for_latch_without_actual_input_or_early_press(self):
        self.press()
        with self.assertRaisesRegex(AssertionError,'before confirmed'):
            observe_estop(self.latest(),0,False,False)
        with self.assertRaisesRegex(AssertionError,'physical ESTOP'):
            check_estop_result(6,self.result,True,False)
        self.states['safety']['di_bits']=4
        _,pressed=observe_estop(self.latest(),0,True,False);self.assertFalse(pressed)
    def test_end_switch_press_is_not_midtravel_estop(self):
        self.press();self.states['safety']['di_bits']=0x85
        with self.assertRaisesRegex(AssertionError,'between endpoint'):
            observe_estop(self.latest(),0,True,False)
    def test_canceled_success_timeout_and_missing_hold_cannot_pass(self):
        for status in (4,5):
            with self.assertRaises(AssertionError):check_estop_result(status,self.result,True,True)
        for key,value in [('reason',6),('outcome',3),('holding_verified',False),
                          ('stopped_confirmed',False),('homed',True),('position_valid',True)]:
            r=dict(self.result);r[key]=value
            with self.assertRaises(AssertionError):check_estop_result(6,r,True,True)
    def test_stale_charging_bumper_extra_latch_motion_and_unexpected_fault_fail(self):
        mutations=[('battery','charging',True),('safety','di_bits',0x94),
            ('safety','safety_latches',3),('drive','left_mm_s',1),
            ('mechanism','rotate_state',2),('mechanism','lift_fault_code',0x800C),
            ('system','watchdog_unhealthy_count',1)]
        original=deepcopy(self.states)
        for bucket,key,value in mutations:
            self.states=deepcopy(original);self.states[bucket][key]=value
            with self.assertRaises(AssertionError):check_estop_states(self.latest(),10.1)
        self.states=original
        with self.assertRaises(AssertionError):check_estop_states(self.latest(),10.6)
    def test_release_or_restored_home_breaks_held_observation(self):
        self.press();self.states['safety']['di_bits']=4
        with self.assertRaises(AssertionError):check_estop_hold(self.latest())
        self.press();self.states['mechanism']['lift_homed']=True
        with self.assertRaises(AssertionError):check_estop_hold(self.latest())
    def test_feedback_deadline_applies_only_before_terminal(self):
        self.press();feedback=[dict(action_id=1202,at=8.)]
        with self.assertRaisesRegex(AssertionError,'feedback stale'):
            check_estop_states(self.latest(),10.1,1202,feedback)
        check_estop_states(self.latest(),10.1,None,feedback)

if __name__=='__main__':unittest.main()
