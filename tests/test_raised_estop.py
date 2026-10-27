import sys
import unittest
import json
import tempfile
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
from raised_estop_probe import EmergencySettle,motion_evidence,start_requested
from raised_wheel_probe import guard


def d(left=0,right=0,seq=5):
    return dict(left_mm_s=left,right_mm_s=right,last_exec_seq=seq)


class EmergencyTests(unittest.TestCase):
    def test_local_start_nonce_and_missing_request(self):
        with tempfile.TemporaryDirectory() as directory:
            path=Path(directory)/'start.json'
            self.assertFalse(start_requested(path,'current-session'))
            path.write_text(json.dumps(dict(token='old-session',action='start')),encoding='utf-8')
            with self.assertRaises(RuntimeError):
                start_requested(path,'current-session')
            path.write_text(json.dumps(dict(token='current-session',action='start')),encoding='utf-8-sig')
            self.assertTrue(start_requested(path,'current-session'))
            path.write_text(json.dumps(dict(token='current-session',action='clear')),encoding='utf-8')
            with self.assertRaises(RuntimeError):
                start_requested(path,'current-session')

    def test_recent_actual_motion_required(self):
        rows=[dict(monotonic=1+i*.02,velocity_valid=True,left_mm_s=50,right_mm_s=50) for i in range(5)]
        self.assertEqual(motion_evidence(rows,.9,1.1),5)
        with self.assertRaises(RuntimeError):
            motion_evidence(rows[:4],.9,1.1)
        with self.assertRaises(RuntimeError):
            motion_evidence(rows,.9,1.5)
        rows[-1]['velocity_valid']=False
        with self.assertRaises(RuntimeError):
            motion_evidence(rows,.9,1.1)

    def test_short_settle_and_stable_execution(self):
        check=EmergencySettle(1)
        check.observe(d(50,50),1,1)
        check.observe(d(-13,-6),1.03,1.03)
        check.observe(d(),1.07,1.07)
        check.observe(d(),1.31,1.31)
        check.observe(d(),2,2)
        self.assertEqual(check.exec_after_settle,5)

    def test_excess_reverse(self):
        with self.assertRaises(RuntimeError):
            EmergencySettle(1).observe(d(-21,0),1.02,1.02)

    def test_prolonged_reverse(self):
        check=EmergencySettle(1)
        check.observe(d(-6,0),1.02,1.02)
        with self.assertRaises(RuntimeError):
            check.observe(d(-6,0),1.13,1.13)

    def test_failure_to_stop(self):
        with self.assertRaises(RuntimeError):
            EmergencySettle(1).observe(d(10,0),1.31,1.31)

    def test_execution_changes_after_settle(self):
        check=EmergencySettle(1)
        check.observe(d(seq=5),1.31,1.31)
        with self.assertRaises(RuntimeError):
            check.observe(d(seq=6),1.4,1.4)

    def test_hardware_input_latch_and_counters(self):
        latest={
            'drive':dict(velocity_valid=True,command_tracking_valid=True,last_rx_seq=5,last_exec_seq=5,
                         left_mm_s=0,right_mm_s=0,feedback_linear_mm_s=0,feedback_angular_mrad_s=0),
            'safety':dict(data_valid=True,di_bits=133,safety_latches=1,blocked_directions=255),
            'mechanism':dict(lift_status_valid=True,rotate_status_valid=True,lift_state=1,rotate_state=1,
                            lift_fault_code=0,rotate_fault_code=0),
            'system':dict(agent_online=True,health_valid=True,watchdog_unhealthy_count=0,
                          accepted_commands=4,rejected_commands=1,light_tx_errors=0,reset_cause_bits=2,uptime_ms=100)}
        baseline=dict(accepted_commands=0,rejected_commands=0,light_tx_errors=0,reset_cause_bits=2,uptime_ms=1)
        arrivals={k:1 for k in latest}
        guard(latest,arrivals,1,baseline,5,estopped=True,stopping=True)
        with self.assertRaises(RuntimeError):
            guard(latest,arrivals,1,baseline,5)
        latest['system']['rejected_commands']=2
        with self.assertRaises(RuntimeError):
            guard(latest,arrivals,1,baseline,5,estopped=True,stopping=True)
        latest['system']['rejected_commands']=1
        latest['safety']['di_bits']=5
        with self.assertRaises(RuntimeError):
            guard(latest,arrivals,1,baseline,5,estopped=True,stopping=True)
        latest['safety']['di_bits']=133
        latest['safety']['safety_latches']=0
        with self.assertRaises(RuntimeError):
            guard(latest,arrivals,1,baseline,5,estopped=True,stopping=True)


if __name__=='__main__':
    unittest.main()
