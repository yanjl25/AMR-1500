import sys
import unittest
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
from raised_wheel_probe import StopSettle, guard


def drive(seq=1,left=0,right=0):
    return dict(last_rx_seq=seq,left_mm_s=left,right_mm_s=right)


class StopTests(unittest.TestCase):
    def test_no_phase_change_before_ack(self):
        self.assertFalse(StopSettle(2,0).observe(drive(1,-9,0),.01,.01))

    def test_missing_ack_timeout(self):
        with self.assertRaises(RuntimeError):
            StopSettle(2,0).observe(drive(1),.31,.31)

    def test_small_short_settle_preserved(self):
        check=StopSettle(1,0)
        self.assertTrue(check.observe(drive(1,50,50),.01,.01))
        self.assertTrue(check.observe(drive(1,-13,-6),.03,.03))
        self.assertTrue(check.observe(drive(1,0,0),.07,.07))
        self.assertTrue(check.observe(drive(1,0,0),.5,.5))
        self.assertEqual((check.worst_left,check.worst_right),(-13,-6))

    def test_large_reverse_fails(self):
        with self.assertRaises(RuntimeError):
            StopSettle(1,0).observe(drive(1,-21,0),.01,.01)

    def test_long_reverse_fails_even_with_new_samples(self):
        check=StopSettle(1,0)
        check.observe(drive(1,-6,0),.01,.01)
        with self.assertRaises(RuntimeError):
            check.observe(drive(1,-6,0),.12,.12)

    def test_positive_failure_to_stop(self):
        check=StopSettle(1,0)
        check.observe(drive(1,50,50),.01,.01)
        with self.assertRaises(RuntimeError):
            check.observe(drive(1,5,0),.32,.32)

    def test_late_motion_after_stop(self):
        check=StopSettle(1,0)
        check.observe(drive(1),.01,.01)
        with self.assertRaises(RuntimeError):
            check.observe(drive(1,0,10),.9,.9)

    def test_session_reset_after_ack(self):
        check=StopSettle(1,0)
        check.observe(drive(1),.01,.01)
        with self.assertRaises(RuntimeError):
            check.observe(drive(0),.03,.03)

    def test_motion_direction_guard_unchanged(self):
        latest={
            'drive':dict(velocity_valid=True,command_tracking_valid=True,
                         last_rx_seq=1,last_exec_seq=1,left_mm_s=-9,right_mm_s=0,
                         feedback_linear_mm_s=-4,feedback_angular_mrad_s=0),
            'safety':dict(data_valid=True,di_bits=5,safety_latches=0,blocked_directions=16),
            'mechanism':dict(lift_status_valid=True,rotate_status_valid=True,
                            lift_state=1,rotate_state=1,lift_fault_code=0,rotate_fault_code=0),
            'system':dict(agent_online=True,health_valid=True,watchdog_unhealthy_count=0)}
        arrivals={k:1 for k in latest}
        with self.assertRaises(RuntimeError):
            guard(latest,arrivals,1,None,1)
        guard(latest,arrivals,1,None,1,stopping=True)
        latest['safety']['safety_latches']=1
        with self.assertRaises(RuntimeError):
            guard(latest,arrivals,1,None,1,stopping=True)


if __name__=='__main__':
    unittest.main()
