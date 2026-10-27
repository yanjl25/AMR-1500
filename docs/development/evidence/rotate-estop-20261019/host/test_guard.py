import copy,sys,unittest
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'tests'))
from test_rotate_startup_guard import states as fixture
from guard import states,transition_allowed,udp

def base():
    s=fixture();s['mechanism'][1].update(rotate_state=2,rotate_homed=True,rotate_valid=True)
    s['safety'][1]['uptime_ms']=1000
    return s
def held():
    s=base();s['safety'][1].update(di_bits=0x84,safety_latches=1,blocked_directions=255)
    s['mechanism'][1].update(rotate_state=4,rotate_homed=False,rotate_valid=False,rotate_fault_code=0x8003)
    return s
class Guards(unittest.TestCase):
    def test_ordinary_and_expected_held(self):
        self.assertFalse(states(base(),10.1,armed=True))
        self.assertTrue(states(held(),10.1,armed=True,stationary=True))
    def test_early_button_not_a_moving_estop(self):
        with self.assertRaises(AssertionError):states(held(),10.1)
    def test_release_cannot_bypass_latch(self):
        s=held();s['safety'][1]['di_bits']=4
        with self.assertRaises(AssertionError):states(s,10.1,armed=True)
    def test_other_faults_not_hidden_by_expected_estop(self):
        cases=[('safety','di_bits',0x94),('safety','safety_latches',3),('safety','blocked_directions',0),
            ('drive','left_mm_s',1),('mechanism','lift_state',2),('mechanism','rotate_fault_code',0x8002),
            ('battery','charging',True),('battery','bms_online',False),('system','agent_online',False),
            ('system','min_free_heap_bytes',1024),('system','accepted_commands',1)]
        for section,key,value in cases:
            with self.subTest(section=section,key=key):
                s=held();s[section][1][key]=value
                with self.assertRaises(AssertionError):states(s,10.1,armed=True)
    def test_stale_and_still_moving(self):
        with self.assertRaises(AssertionError):states(held(),10.6,armed=True)
        s=held();s['mechanism'][1]['rotate_state']=2
        with self.assertRaises(AssertionError):states(s,10.1,armed=True,stationary=True)
    def test_invalid_reference_requires_bounded_newer_safety(self):
        s=base();s['mechanism'][1]['rotate_valid']=False
        with self.assertRaises(AssertionError):states(s,10.1,armed=True)
        self.assertTrue(transition_allowed(s,10.1,10,1020))
        states(s,10.1,armed=True,transition=True)
        for now,stamp in ((10.15,1020),(10.1,1000),(10.1,990)):
            with self.subTest(now=now,stamp=stamp):
                with self.assertRaises(AssertionError):transition_allowed(s,now,10,stamp)
        s['safety'][1]['uptime_ms']=0xfffffff0
        self.assertTrue(transition_allowed(s,10.1,10,20))
    def test_udp_pressed_deceleration_then_stop(self):
        text='[amr] di=04 mv=1 wd_bad=0 bms=1\n[motor] L vel=0 R vel=0\n[mech] LIFT pos=10 vel=0 tgt=0 ROT pos=20 vel=0 tgt=0'
        self.assertFalse(udp(text,moving=False,max_velocity=450,max_target=300)['pressed'])
        moving=text.replace('di=04 mv=1','di=84 mv=0').replace('ROT pos=20 vel=0 tgt=0','ROT pos=20 vel=-400 tgt=0')
        self.assertTrue(udp(moving,moving=True,max_velocity=450,max_target=300)['pressed'])
        for bad in (moving.replace('-400','-451'),moving.replace('LIFT pos=10 vel=0','LIFT pos=10 vel=1'),moving.replace('di=84','di=94')):
            with self.assertRaises(AssertionError):udp(bad,moving=True,max_velocity=450,max_target=300)
        with self.assertRaises(AssertionError):udp(moving,moving=False,max_velocity=450,max_target=300)
if __name__=='__main__':unittest.main()
