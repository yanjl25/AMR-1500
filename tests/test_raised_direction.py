import sys
import unittest
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
from raised_wheel_probe import CASES, StopSettle, case_guard, reached_direction


def state(left,right,linear,angular):
    return dict(
        drive=dict(velocity_valid=True,command_tracking_valid=True,last_rx_seq=1,last_exec_seq=1,
                   left_mm_s=left,right_mm_s=right,feedback_linear_mm_s=linear,feedback_angular_mrad_s=angular),
        safety=dict(data_valid=True,di_bits=5,safety_latches=0,blocked_directions=16),
        mechanism=dict(lift_status_valid=True,rotate_status_valid=True,lift_state=1,rotate_state=1,
                       lift_fault_code=0,rotate_fault_code=0),
        system=dict(agent_online=True,health_valid=True,watchdog_unhealthy_count=0))


class DirectionTests(unittest.TestCase):
    def test_all_directions_and_body_feedback(self):
        for case,values in [('forward',(50,50,50,0)),('reverse',(-50,-50,-50,0)),
                            ('ccw',(-39,39,0,99)),('cw',(39,-39,0,-99)),
                            ('arc_ccw',(30,70,50,51)),('arc_cw',(70,30,50,-51))]:
            with self.subTest(case=case):
                latest=state(*values)
                case_guard(latest,{k:1 for k in latest},1,None,1,0,case)
                self.assertTrue(reached_direction(latest['drive'],case))
                wrong=state(*[-v for v in values])
                with self.assertRaises(RuntimeError):
                    case_guard(wrong,{k:1 for k in wrong},1,None,1,0,case)
                self.assertFalse(reached_direction(wrong['drive'],case))

    def test_turn_same_direction_or_wrong_body_sign_rejected(self):
        for values in [(39,39,39,0),(-39,39,0,-99),(-39,39,25,99),(-39,39,0,201)]:
            latest=state(*values)
            with self.assertRaises(RuntimeError):
                case_guard(latest,{k:1 for k in latest},1,None,1,0,'ccw')

    def test_arc_bad_curvature_reverse_and_speed(self):
        for values in [(30,70,50,-20),(-6,70,32,50),(30,101,65,90),(30,70,50,101)]:
            latest=state(*values)
            with self.assertRaises(RuntimeError):
                case_guard(latest,{k:1 for k in latest},1,None,1,0,'arc_ccw')
        self.assertFalse(reached_direction(state(50,50,50,0)['drive'],'arc_ccw'))

    def test_invalid_velocity_not_direction_evidence(self):
        d=state(-50,-50,-50,0)['drive']
        d['velocity_valid']=False
        self.assertFalse(reached_direction(d,'reverse'))

    def test_reverse_body_positive_rejected(self):
        latest=state(-50,-50,10,0)
        with self.assertRaises(RuntimeError):
            case_guard(latest,{k:1 for k in latest},1,None,1,0,'reverse')

    def test_direction_guard_keeps_staleness_and_safety(self):
        latest=state(-50,-50,-50,0)
        with self.assertRaises(RuntimeError):
            case_guard(latest,{k:1 for k in latest},1.31,None,1,0,'reverse')
        latest['safety']['safety_latches']=1
        with self.assertRaises(RuntimeError):
            case_guard(latest,{k:1 for k in latest},1,None,1,0,'reverse')

    def test_stop_settle_projects_each_previous_wheel_direction(self):
        for case in ('reverse','ccw','cw'):
            signs=CASES[case][2]
            check=StopSettle(2,0,signs)
            def d(l,r):
                return dict(last_rx_seq=2,left_mm_s=l,right_mm_s=r)
            check.observe(d(40*signs[0],40*signs[1]),.01,.01)
            check.observe(d(-10*signs[0],-6*signs[1]),.03,.03)
            check.observe(d(0,0),.06,.06)
            check.observe(d(0,0),.4,.4)
            self.assertEqual((check.worst_left,check.worst_right),(-10,-6))

    def test_stop_rebound_and_late_motion_rejected(self):
        check=StopSettle(2,0,(-1,-1))
        d=dict(last_rx_seq=2,left_mm_s=21,right_mm_s=0)
        with self.assertRaises(RuntimeError):
            check.observe(d,.01,.01)
        check=StopSettle(2,0,(-1,1))
        d.update(left_mm_s=0)
        check.observe(d,.01,.01)
        d['left_mm_s']=-3
        with self.assertRaises(RuntimeError):
            check.observe(d,.32,.32)


if __name__=='__main__':
    unittest.main()
