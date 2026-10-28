import sys,unittest
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
from lift_extended_plan import plan,check_result,check_endpoint_limit

class ExtendedPlanTests(unittest.TestCase):
    def test_endpoint_roundtrip_uses_real_limits_and_one_home(self):
        steps=plan('limit-roundtrip');self.assertEqual(len(steps),7)
        self.assertTrue(steps[0].home)
        self.assertEqual([s.target_mm for s in steps[1:]],[72,0]*3)
        for step in steps[1:]:
            self.assertTrue(step.endpoint)
            self.assertEqual(step.speed_um_s,10000)
            check_result(step,4,self.result(step))
            with self.assertRaises(AssertionError):
                check_result(step,4,self.result(step,final_height_um=step.target_mm*1000+1000))
            expected=1 if step.target_mm==72 else 2
            check_endpoint_limit(step,dict(data_valid=True,di_bits=expected))
            for bits in (0,3,expected^3):
                with self.assertRaises(AssertionError):
                    check_endpoint_limit(step,dict(data_valid=True,di_bits=bits))
    def result(self,step,**changes):
        data=dict(reason=0,outcome=3 if step.cancel else 2,stopped_confirmed=True,
            holding_verified=True,homed=True,position_valid=True,final_height_um=step.target_mm*1000)
        data.update(changes);return data
    def test_travel_keeps_upper_margin_and_requires_home(self):
        steps=plan('travel');self.assertTrue(steps[0].home)
        self.assertEqual([s.target_mm for s in steps[1:]],[10,35,65])
        self.assertEqual(max(s.speed_um_s for s in steps),2000)
    def test_higher_speeds_are_separate_groups(self):
        self.assertEqual(max(s.speed_um_s for s in plan('speed5')),5000)
        self.assertEqual(max(s.speed_um_s for s in plan('speed10')),10000)
        with self.assertRaises(ValueError):plan('unknown')
    def test_resume_has_new_home_without_repeating_accepted_10mm(self):
        steps=plan('travel-resume')
        self.assertTrue(steps[0].home)
        self.assertEqual([step.target_mm for step in steps[1:]],[35,65])
        self.assertEqual(max(step.speed_um_s for step in steps),2000)
    def test_no_success_without_stop_hold_and_reference(self):
        step=plan('travel')[-1]
        for key in ('stopped_confirmed','holding_verified','homed','position_valid'):
            with self.assertRaises(AssertionError):check_result(step,4,self.result(step,**{key:False}))
    def test_external_tolerance_and_home_tolerance_are_distinct(self):
        step=plan('travel')[-1]
        check_result(step,4,self.result(step,final_height_um=step.target_mm*1000+10000))
        with self.assertRaises(AssertionError):check_result(step,4,self.result(step,final_height_um=75001))
        step=plan('travel')[0]
        with self.assertRaises(AssertionError):check_result(step,4,self.result(step,final_height_um=501))
    def test_physical_height_groups_use_low_speed_and_separate_measurements(self):
        self.assertTrue(plan('map-home')[0].home)
        for group,target in [('map35',35),('map65',65),('map-return35',35)]:
            steps=plan(group);self.assertEqual(len(steps),1)
            self.assertEqual(steps[0].target_mm,target)
            self.assertEqual(steps[0].speed_um_s,1000)
            self.assertEqual(steps[0].timeout_ms,120000)
            self.assertEqual(steps[0].hold_seconds,5)
    def test_resume65_has_fresh_home_and_preserves_original_limits(self):
        steps=plan('map-resume65')
        self.assertEqual(len(steps),2)
        self.assertTrue(steps[0].home)
        self.assertFalse(steps[1].home)
        self.assertEqual(steps[1].target_mm,65)
        for step in steps:
            self.assertEqual((step.speed_um_s,step.timeout_ms,step.hold_seconds),(1000,120000,5))
    def test_mapped_maximum_speed_cancel_waits_for_acceleration(self):
        steps=plan("map-speed10")
        self.assertTrue(steps[0].home)
        self.assertEqual([s.speed_um_s for s in steps],[1000,1000,10000,10000])
        step=plan("map-cancel10")[0]
        self.assertTrue(step.cancel)
        self.assertGreaterEqual(step.cancel_after_seconds,10000/2000)
        self.assertLess(step.cancel_after_seconds,step.timeout_ms/1000)
    def test_canceled_result_cannot_be_treated_as_position_success(self):
        step=plan('cancel10')[0]
        check_result(step,5,self.result(step,final_height_um=2000))
        with self.assertRaises(AssertionError):check_result(step,4,self.result(step))
        with self.assertRaises(AssertionError):check_result(step,5,self.result(step,reason=5))

if __name__=='__main__':unittest.main()
