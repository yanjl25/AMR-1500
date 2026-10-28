import json,sys,tempfile,unittest
from pathlib import Path
from copy import deepcopy
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
from lift_agent_drop_bench import read_armed,check_midtravel,validate_request,check_offline_udp
from lift_extended_plan import plan

class AgentDropBenchTests(unittest.TestCase):
    def setUp(self):
        self.states=dict(safety=dict(data_valid=True,di_bits=4,safety_latches=0),
            mechanism=dict(lift_valid=True,lift_homed=True,lift_state=2,lift_position_mm=25,
                limit_bits=0,lift_fault_code=0,rotate_state=1))
        self.controller=dict(state='armed',trial_token='a'*32,monotonic=10.)
        self.request=dict(kind='lift_drop_requested',trial_token='a'*32,monotonic=10.,
                          action_id=1302,goal_uuid=[1]*16,states=self.states)
    def test_fixed_plan_and_goal_deadline(self):
        steps=plan('limit-agent-drop');self.assertEqual(len(steps),2)
        self.assertTrue(steps[0].home);s=steps[1]
        self.assertTrue(s.agent_drop);self.assertFalse(s.cancel or s.physical_estop or s.endpoint)
        self.assertEqual((s.target_mm,s.speed_um_s,s.timeout_ms),(72,10000,12000))
    def test_fresh_controller_only(self):
        with tempfile.TemporaryDirectory() as temp:
            path=Path(temp)/'controller.json';path.write_text(json.dumps(self.controller))
            self.assertEqual(read_armed(path,10.5)['trial_token'],'a'*32)
            for now in (9.9,12.01):
                with self.assertRaises(AssertionError):read_armed(path,now)
            self.controller['state']='dropped';path.write_text(json.dumps(self.controller))
            with self.assertRaises(AssertionError):read_armed(path,10.1)
    def test_nonce_age_uuid_and_active_goal_validation(self):
        validate_request(self.request,self.controller,10.1)
        for key,value in [('kind','drop_requested'),('trial_token','b'*32),('monotonic',7.),
                          ('monotonic',11.),('action_id',0),('goal_uuid',[1]*15)]:
            request=deepcopy(self.request);request[key]=value
            with self.assertRaises(AssertionError):validate_request(request,self.controller,10.1)
    def test_midtravel_requires_motion_valid_reference_and_no_limit(self):
        check_midtravel(self.states)
        for key,value in [('lift_position_mm',14),('lift_position_mm',46),('lift_state',1),
                          ('lift_valid',False),('lift_homed',False),('limit_bits',1),('lift_fault_code',0x8003)]:
            states=deepcopy(self.states);states['mechanism'][key]=value
            with self.assertRaises(AssertionError):check_midtravel(states)
        for bits in (5,6,0x84,0x14):
            states=deepcopy(self.states);states['safety']['di_bits']=bits
            with self.assertRaises(AssertionError):check_midtravel(states)
    def udp(self):
        return '\n'.join(f'[amr] wd_bad=0 di=04 bms=1\n[motor] L vel=0 R vel=0 | NOCMD run=0\n[mech] LIFT pos={100+i%2} vel=0 tgt=0 ROT pos=0 vel=0 tgt=0' for i in range(8))
    def test_offline_zero_position_and_no_estop_evidence(self):
        self.assertTrue(all(check_offline_udp(self.udp()).values()))
        for text in (self.udp().replace('di=04','di=84'),self.udp().replace('wd_bad=0','wd_bad=1'),
                     self.udp().replace('vel=0 tgt=0 ROT','vel=2 tgt=0 ROT'),
                     self.udp().replace('tgt=0 ROT','tgt=100 ROT')):
            self.assertFalse(all(check_offline_udp(text).values()))
    def test_missing_or_sliding_encoder_records_fail(self):
        self.assertFalse(all(check_offline_udp('').values()))
        text=self.udp().splitlines();indices=[i for i,row in enumerate(text) if '[mech]' in row]
        text[indices[-1]]=text[indices[-1]].replace('pos=101','pos=999')
        self.assertFalse(check_offline_udp('\n'.join(text))['lift_encoder_stable'])

if __name__=='__main__':unittest.main()
