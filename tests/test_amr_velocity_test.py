"""Safety gates for the reusable publisher; no ROS dependency or physical device."""
import sys
from pathlib import Path
from types import SimpleNamespace as S
import unittest
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools'))
from amr_velocity_test import plan, require_graph, require_states, TestAbort


class Gates(unittest.TestCase):
    def graph(self):
        return {'/cmd_vel':dict(publishers=[],subscribers=['amr_drive']),
                '/mechanism_cmd':dict(publishers=[],subscribers=['amr_drive']),
                '/wheel/odom':dict(publishers=['amr_drive'],subscribers=[]),
                '/motion_cmd':dict(publishers=[],subscribers=[])}

    def states(self):
        return dict(diag=S(interface_version=401,build_id=123),
                    safety=S(data_valid=True,estop_latched=False,bumper_front_latched=False,bumper_rear_latched=False,
                             bms_offline_latched=False,low_battery_latched=False,chassis_forward_blocked=False,
                             chassis_reverse_blocked=False,chassis_cw_blocked=False,chassis_ccw_blocked=False),
                    battery=S(data_valid=True,bms_online=True,charging=False,sample_age_ms=10),
                    mechanism=S(init_state=4,motion_allowed=True,lift_referenced=True,rotate_referenced=True,
                                lift_sample_age_ms=10,rotate_sample_age_ms=10,lift_velocity_valid=True,
                                rotate_velocity_valid=True,lift_velocity=0,rotate_velocity=0),
                    odom=S(header=S(frame_id='odom'),child_frame_id='base_link',
                           twist=S(twist=S(linear=S(x=0),angular=S(z=0)))))

    def test_user_plan(self):
        self.assertEqual([x['speed_m_s'] for x in plan()], [.02,-.02,.5,-.5,1,-1])
        self.assertTrue(all(x['hold_s']==2 for x in plan()))

    def test_invalid_plan(self):
        for v in [0,1.01,float('inf'),float('nan')]:
            with self.subTest(v=v),self.assertRaises(ValueError):plan(v)
        for h in [0,2.1,float('nan')]:
            with self.assertRaises(ValueError):plan(hold=h)

    def test_duplicate_or_missing_node(self):
        for nodes in [[], [('amr_drive','/')]*2]:
            with self.assertRaises(TestAbort):require_graph(nodes,self.graph(),'tester')

    def test_foreign_command_publisher_and_old_entities(self):
        for topic,field,value in [('/cmd_vel','publishers',['other']),('/mechanism_cmd','publishers',['other']),
                                  ('/wheel/odom','publishers',['amr_drive']*2),
                                  ('/motion_cmd','subscribers',['amr_drive'])]:
            g=self.graph();g[topic][field]=value
            with self.subTest(topic=topic),self.assertRaises(TestAbort):require_graph([('amr_drive','/')],g,'tester')

    def test_own_publisher_allowed(self):
        g=self.graph();g['/cmd_vel']['publishers']=['tester']
        require_graph([('amr_drive','/')],g,'tester')

    def test_each_stale_stream(self):
        s=self.states()
        for key in s:
            at={k:10 for k in s};at[key]=0
            with self.subTest(key=key),self.assertRaises(TestAbort):require_states(s,at,10,123)

    def test_faults_and_unexpected_motion(self):
        for group,field,value in [('diag','build_id',124),('safety','estop_latched',True),
                                  ('battery','bms_online',False),('battery','charging',True),
                                  ('mechanism','init_state',2),('mechanism','lift_referenced',False),
                                  ('mechanism','lift_velocity_valid',False),('mechanism','rotate_velocity',.1)]:
            s=self.states();setattr(s[group],field,value)
            with self.subTest(group=group,field=field),self.assertRaises(TestAbort):require_states(s,{k:10 for k in s},10,123)

    def test_each_named_safety_inhibit(self):
        fields = ('estop_latched','bumper_front_latched','bumper_rear_latched',
                  'bms_offline_latched','low_battery_latched','chassis_forward_blocked',
                  'chassis_reverse_blocked','chassis_cw_blocked','chassis_ccw_blocked')
        for field in fields:
            state=self.states();setattr(state['safety'],field,True)
            with self.subTest(field=field),self.assertRaises(TestAbort):
                require_states(state,{k:10 for k in state},10,123)

    def test_valid_readiness(self):
        s=self.states();require_states(s,{k:10 for k in s},10,123)


if __name__=='__main__':unittest.main()
