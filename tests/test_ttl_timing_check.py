import sys
import unittest
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
from ttl_timing_check import check


def fixture():
    last=dict(drive=dict(last_rx_seq=20,last_exec_seq=20,velocity_valid=True,left_mm_s=0,right_mm_s=0),
              system=dict(accepted_commands=20,rejected_commands=0,health_valid=True,watchdog_unhealthy_count=0))
    events=[dict(kind='sent',seq=i+1,mode=1,enable=True,speed=50,angular=0,ttl=100) for i in range(20)]
    events += [dict(kind='drive',uptime_ms=1000),dict(kind='drive',uptime_ms=5000),
               dict(kind='refresh_stopped',finish='ttl'),dict(kind='finished',latest=last)]
    timing=dict(complete=True,reference_exact_local=True,coherent=True,relative_us={},
        record=dict(state=3,reason=1,cmd_rx=20,armed_at=2000000,event_observed_at=3000000,
                    ended_at=3200000,invalid_feedback_samples=0))
    return events,timing


class TTLTests(unittest.TestCase):
    def test_pure_fixture(self):
        self.assertTrue(check(*fixture())['passed'])

    def test_stop_failure_and_duplicate_sequence_rejected(self):
        for field,value in [('mode',0),('seq',1),('ttl',200)]:
            events,timing=fixture()
            events[19][field]=value
            self.assertFalse(check(events,timing)['passed'])
        events,timing=fixture()
        events.append(dict(kind='failed'))
        self.assertFalse(check(events,timing)['passed'])

    def test_wrong_reason_and_old_frozen_record_rejected(self):
        for field,value in [('reason',2),('reason',5),('armed_at',100),('cmd_rx',21),('invalid_feedback_samples',1)]:
            events,timing=fixture()
            timing['record'][field]=value
            self.assertFalse(check(events,timing)['passed'])

    def test_missing_success_and_incomplete_record(self):
        events,timing=fixture()
        with self.assertRaises(ValueError):
            check(events[:-1],timing)
        timing['complete']=False
        self.assertFalse(check(events,timing)['passed'])


if __name__=='__main__':
    unittest.main()
