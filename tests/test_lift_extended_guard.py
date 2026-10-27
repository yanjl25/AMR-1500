import sys,unittest
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
from lift_extended_guard import check_extended_states,failure_details

class ExtendedGuardTests(unittest.TestCase):
    def test_endpoint_envelope_is_explicit_and_still_bounded(self):
        self.latest['mechanism'][1]['lift_position_mm']=72
        with self.assertRaisesRegex(AssertionError,'envelope'):
            check_extended_states(self.latest,10.1)
        check_extended_states(self.latest,10.1,height_bounds=(-10,82))
        for value in (-11,83):
            self.latest['mechanism'][1]['lift_position_mm']=value
            with self.assertRaisesRegex(AssertionError,'envelope'):
                check_extended_states(self.latest,10.1,height_bounds=(-10,82))
    def setUp(self):
        states=dict(drive=dict(velocity_valid=True,left_mm_s=0,right_mm_s=0),
            safety=dict(data_valid=True,safety_latches=0,di_bits=4),
            mechanism=dict(lift_status_valid=True,rotate_status_valid=True,rotate_state=1,
                rotate_valid=False,lift_fault_code=0,rotate_fault_code=0,limit_valid_bits=3,
                lift_valid=True,lift_homed=True,lift_position_mm=37,lift_state=2),
            battery=dict(data_valid=True,bms_online=True,charging=False),
            system=dict(agent_online=True,health_valid=True,watchdog_unhealthy_count=0))
        self.latest={key:(10.,value) for key,value in states.items()}
    def test_moving_lift_with_stationary_rotation_passes(self):
        check_extended_states(self.latest,10.1,need_home=True)
    def test_rotation_nonzero_state_is_still_rejected(self):
        self.latest['mechanism'][1]['rotate_state']=2
        with self.assertRaisesRegex(AssertionError,'Rotation not stationary: state=2'):
            check_extended_states(self.latest,10.1)
    def test_invalid_rotation_and_lift_fault_have_distinct_reasons(self):
        self.latest['mechanism'][1]['rotate_status_valid']=False
        with self.assertRaisesRegex(AssertionError,'Rotation status invalid'):
            check_extended_states(self.latest,10.1)
        self.latest['mechanism'][1]['rotate_status_valid']=True
        self.latest['mechanism'][1]['lift_fault_code']=0x8003
        with self.assertRaisesRegex(AssertionError,'Mechanism fault: lift=0x8003'):
            check_extended_states(self.latest,10.1)
    def test_safety_and_topic_staleness_still_reject(self):
        self.latest['safety'][1]['safety_latches']=1
        with self.assertRaisesRegex(AssertionError,'Safety inhibits'):
            check_extended_states(self.latest,10.1)
        self.latest['safety'][1]['safety_latches']=0
        with self.assertRaisesRegex(AssertionError,'Stale mechanism'):
            self.latest['drive']=(10.4,self.latest['drive'][1])
            self.latest['safety']=(10.4,self.latest['safety'][1])
            check_extended_states(self.latest,10.51)
    def test_stationary_and_home_are_required_when_selected(self):
        with self.assertRaisesRegex(AssertionError,'Lift not stationary'):
            check_extended_states(self.latest,10.1,stationary=True)
        self.latest['mechanism'][1]['lift_valid']=False
        with self.assertRaisesRegex(AssertionError,'Valid HOME required'):
            check_extended_states(self.latest,10.1,need_home=True)
    def test_active_feedback_deadline_unchanged(self):
        with self.assertRaisesRegex(AssertionError,'Action feedback stale'):
            check_extended_states(self.latest,10.1,active_id=720,feedback=[dict(action_id=720,at=9.3)])
    def test_failure_snapshot_frozen_before_cleanup(self):
        self.latest['mechanism'][1]['rotate_state']=2
        row=failure_details(AssertionError('Rotation not stationary'),self.latest,10.1,720)
        self.latest['mechanism'][1]['rotate_state']=1
        self.assertEqual(row['states']['mechanism']['rotate_state'],2)
        self.assertEqual(row['active_action_id'],720)
        self.assertAlmostEqual(row['state_ages']['mechanism'],.1)
    def test_blank_assertion_is_never_saved_as_empty_error(self):
        row=failure_details(AssertionError(),self.latest,10.1,720)
        self.assertEqual(row['error'],'AssertionError')

if __name__=='__main__':unittest.main()
