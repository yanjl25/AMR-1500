import copy,sys,unittest
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
from rotate_startup_guard import check_states,check_center,check_udp,require_age,describe_streams,check_held_states,validate_observer_activation
from rotate_startup_guard import check_position_states,position_route_mdeg,circular_error_mdeg,PositionProgress,mrad_to_mdeg,mdeg_to_mrad

def states():
    return {k:(10,v) for k,v in dict(
        drive=dict(velocity_valid=True,left_mm_s=0,right_mm_s=0),
        safety=dict(data_valid=True,safety_latches=0,di_bits=4,blocked_directions=0),
        mechanism=dict(lift_status_valid=True,lift_state=1,lift_fault_code=0,
            rotate_status_valid=True,rotate_state=3,rotate_fault_code=0,rotate_homed=False,
            rotate_valid=False,rotate_position_mrad=0),
        battery=dict(data_valid=True,bms_online=True,charging=False,pack_ma=500),
        system=dict(agent_online=True,health_valid=True,watchdog_unhealthy_count=0,
            accepted_commands=0,min_free_heap_bytes=10280)).items()}

class Guards(unittest.TestCase):
    def test_explicit_70deg_speed_envelope_preserves_other_guards(self):
        with self.assertRaises(AssertionError):
            PositionProgress(0,1,180000).observe(7000,1.1)
        p=PositionProgress(0,1,180000,max_speed_mdeg_s=105000)
        p.observe(7000,1.1)
        self.assertEqual(p.travel,7000)
        with self.assertRaises(AssertionError):p.observe(20000,1.2)
        with self.assertRaises(AssertionError):
            PositionProgress(0,1,180000,max_speed_mdeg_s=105000).observe(-2100,1.1)
        with self.assertRaises(AssertionError):
            PositionProgress(0,1,180000,max_speed_mdeg_s=120001)
    def test_topic_mrad_and_action_mdeg_units(self):
        self.assertEqual(mdeg_to_mrad(90000),1571)
        self.assertAlmostEqual(mrad_to_mdeg(1571),90000,delta=30)
        self.assertAlmostEqual(mrad_to_mdeg(-3142),-180000,delta=30)
    def test_position_uses_valid_reference_at_nonzero_angle(self):
        s=states();s['mechanism'][1].update(rotate_state=1,rotate_homed=True,rotate_valid=True,rotate_position_mrad=1571)
        check_position_states(s,10.1,stationary=True)
        with self.assertRaises(AssertionError):check_states(s,10.1)
        for key in ('rotate_homed','rotate_valid'):
            x=copy.deepcopy(s);x['mechanism'][1][key]=False
            with self.assertRaises(AssertionError):check_position_states(x,10.1)
        s['mechanism'][1]['rotate_state']=2
        with self.assertRaises(AssertionError):check_position_states(s,10.1,stationary=True)
    def test_position_route_preserves_signed_direction(self):
        self.assertEqual(position_route_mdeg(180000,270000),90000)
        self.assertEqual(position_route_mdeg(180000,-90000),-270000)
        self.assertEqual(position_route_mdeg(180000,0),180000)
        self.assertEqual(position_route_mdeg(270000,0),90000)
        self.assertEqual(position_route_mdeg(90000,0),-90000)
        self.assertEqual(position_route_mdeg(359000,0),0)
        self.assertEqual(position_route_mdeg(90001,90000),0)
        with self.assertRaises(AssertionError):position_route_mdeg(0,360000)
    def test_position_progress_wraps_both_directions(self):
        p=PositionProgress(359000,1,90000);p.observe(2000,1.1)
        self.assertEqual(p.travel,3000)
        p=PositionProgress(1000,1,-90000);p.observe(358000,1.1)
        self.assertEqual(p.travel,-3000)
        self.assertEqual(circular_error_mdeg(179800,-180000),-200)
        p=PositionProgress(0,0xfffffff0/1000,90000)
        p.observe(3000,84/1000)
        self.assertEqual(p.travel,3000)
    def test_position_guard_rejects_reversal_jump_gap_and_overshoot(self):
        for angle,stamp in [(-2100,1.1),(10000,1.1),(100,1.7),(1,1)]:
            with self.subTest(angle=angle,stamp=stamp):
                p=PositionProgress(0,1,90000)
                with self.assertRaises(AssertionError):p.observe(angle,stamp)
        p=PositionProgress(0,1,3000);p.observe(4500,1.1)
        with self.assertRaises(AssertionError):p.observe(6500,1.2)
        p=PositionProgress(0,1,90000);p.observe(0,1)
        self.assertEqual(p.travel,0)
    def test_activation_is_bound_to_fresh_nonce(self):
        validate_observer_activation(dict(token='abc',action='observe'),'abc',.1)
        for packet,age in [(dict(token='old',action='observe'),.1),
            (dict(token='abc',action='start'),.1),(dict(token='abc',action='observe'),2),
            (dict(token='abc',action='observe'),-.1)]:
            with self.assertRaises(AssertionError):validate_observer_activation(packet,'abc',age)
    def test_partial_streams_are_described(self):
        r=describe_streams({'safety':(10,{})},{'safety':2},10.1)
        self.assertEqual(r['missing'],['battery','drive','mechanism','system'])
        self.assertEqual(r['counts']['safety'],2);self.assertEqual(r['counts']['battery'],0)
        self.assertEqual(r['stale'],[])
        self.assertEqual(describe_streams({'safety':(10,{})},{},10.6)['stale'],['safety'])
    def test_held_check_does_not_pass_home(self):
        s=states();s['safety'][1].update(di_bits=0x84,safety_latches=1,blocked_directions=255)
        s['mechanism'][1]['rotate_state']=1
        self.assertTrue(check_held_states(s,10.1))
        with self.assertRaises(AssertionError):check_states(s,10.1)
        s['safety'][1]['di_bits']=4
        with self.assertRaises(AssertionError):check_held_states(s,10.1)
    def test_independent_snapshot_clock_and_wrap(self):
        # Safety may legitimately be 2ms newer than motor feedback.
        now=32006000
        require_age(now,31997000,100000,'feedback')
        require_age(now,31999000,100000,'safety')
        require_age(1000,0xfffffff0,100000,'wrapped')
        for stamp in (now+1000,now-100000):
            with self.assertRaises(AssertionError):require_age(now,stamp,100000,'invalid')
    def test_udp_stationary_and_rotation_envelope(self):
        text='[amr] di=04 mv=1 wd_bad=0 bms=1\n[motor] L vel=0 R vel=0\n[mech] LIFT pos=10 vel=0 tgt=0 ROT pos=20 vel=0 tgt=0'
        self.assertEqual(check_udp(text),[10,20])
        moving=text.replace('ROT pos=20 vel=0 tgt=0','ROT pos=20 vel=-600000 tgt=-527000')
        self.assertEqual(check_udp(moving,True),[10,20])
        for bad in [moving.replace('-527000','-800000'),moving.replace('-600000','-950000'),text.replace('di=04','di=84'),text.replace('LIFT pos=10 vel=0','LIFT pos=10 vel=1')]:
            with self.assertRaises(AssertionError):check_udp(bad,True)
    def test_homing_and_hold(self):
        s=states();self.assertFalse(check_states(s,10.1))
        s['mechanism'][1].update(rotate_state=1,rotate_homed=True,rotate_valid=True)
        self.assertTrue(check_states(s,10.1))
    def test_each_unsafe_condition(self):
        cases=[('safety','safety_latches',1),('safety','di_bits',0x84),('safety','di_bits',0x14),
            ('safety','blocked_directions',64),('drive','left_mm_s',1),('mechanism','lift_state',2),
            ('mechanism','rotate_fault_code',1),('battery','charging',True),('battery','pack_ma',-1),
            ('system','agent_online',False),('system','accepted_commands',1)]
        for name,key,value in cases:
            with self.subTest(name=name,key=key):
                s=states();s[name][1][key]=value
                with self.assertRaises(AssertionError):check_states(s,10.1)
        with self.assertRaises(AssertionError):check_states(states(),10.6)
    def test_both_edges_and_midpoint(self):
        r=dict(s_status=dict(auto_home_started=True,online=True,motion_configured=True,
            action=dict(action_id=0xffffffff,result=2,reason=0,homed=True,position_valid=True,position=1000),
            drive_target=0,feedback=dict(velocity=0,stopped_confirmed=True,holding_verified=True),
            entry_encoder=-1000000,exit_encoder=1000001,center_encoder=0),
            s_action=dict(have_entry=True,have_exit=True))
        self.assertAlmostEqual(check_center(r)['window_width_deg'],2.000001)
        for field,value in [('center_encoder',1),('exit_encoder',-2000000)]:
            x=copy.deepcopy(r);x['s_status'][field]=value
            with self.assertRaises(AssertionError):check_center(x)
        r['s_action']['have_entry']=False
        with self.assertRaises(AssertionError):check_center(r)
if __name__=='__main__':unittest.main()
