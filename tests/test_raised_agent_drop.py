import sys
import unittest
import json
import tempfile
from unittest.mock import Mock
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
from raised_agent_drop_controller import offline_check
from raised_agent_reconnect_check import check
from raised_agent_drop_probe import controller_ready, write_drop_request


def log(motor='0', mechanism='0', n=5):
    return '\n'.join([
        f'[motor] L vel={motor} R vel=0 | NOCMD cmd=-100,100\n'
        f'[mech] LIFT vel={mechanism} tgt=0 ROT vel=0 tgt=0'
        for _ in range(n)])


class OfflineTests(unittest.TestCase):
    def test_drop_request_serializes_nested_integer_scalars(self):
        class UInt8:
            def __int__(self):
                return 255
        event=dict(kind='drop_requested',latest=dict(system=dict(light_target_rgb=[UInt8(),0,0])))
        with tempfile.TemporaryDirectory() as directory:
            path=Path(directory)/'drop.json'
            write_drop_request(path,event)
            actual=json.loads(path.read_text(encoding='utf-8'))
            self.assertEqual(actual['latest']['system']['light_target_rgb'],[255,0,0])
            self.assertFalse(path.with_suffix('.tmp').exists())

    def test_controller_heartbeat_transient_and_expiry(self):
        path=Mock()
        path.read_text.side_effect=[FileNotFoundError(),json.dumps(dict(state='armed',monotonic=10))]
        self.assertTrue(controller_ready(path,11))
        path.read_text.side_effect=[FileNotFoundError()]*3
        self.assertFalse(controller_ready(path,11))
        path.read_text.side_effect=None
        for state,stamp in [('armed',8),('armed',12),('failed',10)]:
            path.read_text.return_value=json.dumps(dict(state=state,monotonic=stamp))
            self.assertFalse(controller_ready(path,11))

    def test_stationary_accepts_cached_nonzero_target(self):
        # UDP cmd is a historical cache, not the current submitted driver target.
        self.assertTrue(all(offline_check(log()).values()))

    def test_one_bad_sample_rejected(self):
        self.assertFalse(all(offline_check(log(n=4)+'\n'+log(motor='1',n=1)).values()))

    def test_no_command_invalid_state_rejected(self):
        self.assertFalse(all(offline_check(log().replace('NOCMD','CMD')).values()))

    def test_mechanism_motion_rejected(self):
        self.assertFalse(all(offline_check(log(mechanism='1')).values()))

    def test_old_zeros_do_not_mask_new_motion(self):
        self.assertFalse(all(offline_check(log()+ '\n'+log(motor='50')).values()))

    def test_insufficient_or_missing_evidence_rejected(self):
        self.assertFalse(all(offline_check(log(n=4)).values()))
        self.assertFalse(all(offline_check('').values()))


def fixture():
    before=dict(passed=True,docker_state=dict(Running=False),request=dict(last_seq=20,
        latest=dict(system=dict(reset_cause_bits=2,uptime_ms=100,light_tx_errors=0))))
    fields=dict(
        drive=dict(velocity_valid=True,command_tracking_valid=True,last_rx_seq=0,last_exec_seq=0,
            left_mm_s=0,right_mm_s=0,feedback_linear_mm_s=0,feedback_angular_mrad_s=0),
        safety=dict(data_valid=True,di_bits=5,safety_latches=0,blocked_directions=16),
        mechanism=dict(lift_status_valid=True,rotate_status_valid=True,lift_state=1,rotate_state=1,
            lift_fault_code=0,rotate_fault_code=0),
        battery=dict(data_valid=True,bms_online=True,temperature_valid=True),
        system=dict(accepted_commands=20,rejected_commands=0,reset_cause_bits=2,health_valid=True,
            agent_online=True,watchdog_unhealthy_count=0,light_state_valid=True,light_tx_errors=0))
    after=[dict(kind=k,monotonic=float(i),uptime_ms=1000+i*1000,**v)
        for i in range(12) for k,v in fields.items()]
    return before,after


class ReconnectTests(unittest.TestCase):
    def test_normal_fixture(self):
        self.assertTrue(check(*fixture())['passed'])

    def test_replay_motion_counter_reset_and_stale_data_rejected(self):
        cases=[('drive','last_rx_seq',20),('drive','left_mm_s',1),
            ('system','accepted_commands',21),('system','accepted_commands',0),
            ('system','reset_cause_bits',4),('battery','data_valid',False),
            ('safety','safety_latches',1),('mechanism','lift_state',2)]
        for kind,field,value in cases:
            with self.subTest(kind=kind,field=field):
                before,after=fixture()
                rows=[r for r in after if r['kind']==kind]
                rows[-1][field]=value
                self.assertFalse(check(before,after)['passed'])

    def test_offline_or_duration_evidence_required(self):
        before,after=fixture()
        before['passed']=False
        self.assertFalse(check(before,after)['passed'])
        before,after=fixture()
        self.assertFalse(check(before,after[:10])['passed'])


if __name__=='__main__':
    unittest.main()
