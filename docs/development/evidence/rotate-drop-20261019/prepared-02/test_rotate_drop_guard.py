import copy,sys,unittest
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
from test_rotate_startup_guard import states
from rotate_drop_guard import live_states,reconnect_states,runtime,udp,preflight_runtime,forward_raw_motion
class Guard(unittest.TestCase):
    def base(self):
        s=states();s['system'][1].update(rejected_commands=0,reset_cause_bits=1,uptime_ms=2000)
        s['mechanism'][1].update(rotate_state=1,rotate_homed=True,rotate_valid=True)
        return s
    def test_live(self):live_states(self.base(),10.1,True)
    def test_live_faults(self):
        for section,key,value in [('safety','di_bits',0x84),('safety','blocked_directions',1),
            ('system','rejected_commands',1),('mechanism','rotate_valid',False),('battery','charging',True),
            ('drive','left_mm_s',1),('mechanism','lift_state',2)]:
            with self.subTest(key=key):
                s=self.base();s[section][1][key]=value
                with self.assertRaises(AssertionError):live_states(s,10.1)
    def reconnected(self):
        s=self.base();s['mechanism'][1].update(rotate_homed=False,rotate_valid=False,rotate_state=4,rotate_fault_code=0x8003)
        return s
    def test_reconnect(self):reconnect_states(self.reconnected(),10.1,dict(uptime_ms=1000,reset_cause_bits=1,accepted_commands=0))
    def test_reconnect_guards(self):
        before=dict(uptime_ms=1000,reset_cause_bits=1,accepted_commands=0)
        for section,key,value in [('mechanism','rotate_homed',True),('mechanism','rotate_state',2),
            ('system','uptime_ms',900),('system','reset_cause_bits',2),('system','accepted_commands',1),
            ('safety','safety_latches',1),('battery','charging',True)]:
            with self.subTest(key=key):
                s=self.reconnected();s[section][1][key]=value
                with self.assertRaises(AssertionError):reconnect_states(s,10.1,before)
        with self.assertRaises(AssertionError):reconnect_states(self.reconnected(),11,before)
    def test_udp_offline_motion_permission_need_not_be_one(self):
        text='[amr] di=00 mv=0 wd_bad=0 bms=1\n[motor] L vel=0 R vel=0\n[mech] LIFT pos=10 vel=0 tgt=0 ROT pos=20 vel=0 tgt=0'
        self.assertEqual(udp(text,moving=False)['positions'],[10,20])
        for bad in (text.replace('di=00','di=80'),text.replace('bms=1','bms=0'),text.replace('ROT pos=20 vel=0','ROT pos=20 vel=1')):
            with self.assertRaises(AssertionError):udp(bad,moving=False)
    def test_swd_reason_and_restart(self):
        root=Path(__file__).resolve().parents[2]
        import json
        p=root/'docs/rotate-action-captures/20261019/estop-01/release-runtime.json'
        r=json.loads(p.read_text(encoding='utf-8'))
        r['snapshot_safety'].update(estop=False,blocked_directions=0)
        runtime(r,online=False)
        for field,value in [('reason',6),('homed',True),('position_valid',True),('action_id',2301)]:
            x=copy.deepcopy(r);x['s_status']['action'][field]=value
            with self.assertRaises(AssertionError):runtime(x,online=False)
        with self.assertRaises(AssertionError):runtime(r,online=True)
        with self.assertRaises(AssertionError):runtime(r,online=False,anchor=r['s_status']['feedback']['position']+100001)
    def test_preflight_reference_and_interlocks(self):
        import json
        root=Path(__file__).resolve().parents[2]
        r=json.loads((root/'docs/rotate-action-captures/20261019/home-07/home-runtime.json').read_text(encoding='utf-8'))
        preflight_runtime(r)
        for section,key,value in [('snapshot_safety','estop',True),('snapshot_safety','blocked_directions',255),
            ('snapshot_bms','charging',True),('s_status','online',False),('s_status','motion_permitted',False)]:
            x=copy.deepcopy(r);x[section][key]=value
            with self.assertRaises(AssertionError):preflight_runtime(x)
    def test_configured_raw_polarity(self):
        # Actual interrupted trial was physically CCW with raw negative velocity.
        row=dict(velocity=-3169344,target=-3165614)
        self.assertTrue(forward_raw_motion(row,-1))
        self.assertFalse(forward_raw_motion(row,1))
        self.assertTrue(forward_raw_motion(dict(velocity=3169344,target=3165614),1))
        for sign in (-1,1):
            for velocity,target in ((0,0),(0,sign),(sign,0),(-sign,sign),(sign,-sign)):
                with self.subTest(sign=sign,velocity=velocity,target=target):
                    self.assertFalse(forward_raw_motion(dict(velocity=velocity,target=target),sign))
        for sign in (0,2):
            with self.assertRaises(AssertionError):forward_raw_motion(row,sign)
if __name__=='__main__':unittest.main()
