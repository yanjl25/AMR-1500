import copy
import math
import os
from pathlib import Path
import subprocess
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools'))
from amr_demo_plan import (DemoConfig, DemoError, OdomProgress, CommandProgress, check_result,
                           check_states, check_tray_turn, describe, limit_complete, tray_targets)
from amr_function_demo import Demo
from rk_handoff_bench import HandoffBench


def state_fixture():
    return {key: (10., value) for key, value in {
        'system': dict(agent_online=True, health_valid=True, watchdog_unhealthy_count=0,
                       velocity_valid=True, velocity_age_ms=1, odom_valid=True, odom_age_ms=1,
                       odom_fault=0, odom_time_synced=True, odom_publishing=True,
                       left_mm_s=0, right_mm_s=0),
        'safety': dict(data_valid=True, safety_latches=0, di_bits=6),
        'mechanism': dict(lift_status_valid=True, rotate_status_valid=True, lift_fault_code=0,
                          rotate_fault_code=0, limit_valid_bits=3, limit_bits=2,
                          lift_state=1, rotate_state=1, lift_homed=True, lift_valid=True,
                          rotate_homed=True, rotate_valid=True),
        'battery': dict(data_valid=True, bms_online=True, charging=False, pack_ma=700),
        'odom': dict(x=0., y=0., yaw=0., stamp=10.)}.items()}


class PlanTests(unittest.TestCase):
    def test_explicit_home_preparation_keeps_safety_and_feedback_guards(self):
        latest = state_fixture()
        m = latest['mechanism'][1]
        m['lift_homed'] = m['lift_valid'] = False
        m['rotate_homed'] = m['rotate_valid'] = False
        with self.assertRaises(DemoError):check_states(latest,10.)
        check_states(latest,10.,need_lift=False,need_rotate=False)
        latest['safety'][1]['safety_latches'] = 16
        with self.assertRaises(DemoError):
            check_states(latest,10.,need_lift=False,need_rotate=False)
        latest['safety'][1]['safety_latches'] = 0
        m['limit_valid_bits'] = 0
        with self.assertRaises(DemoError):
            check_states(latest,10.,need_lift=False,need_rotate=False)

    def test_old_packet_rejection_does_not_invalidate_fresh_acknowledgements(self):
        p = CommandProgress(10.)
        p.record(9, 10.01)
        p.record(10, 10.2)
        p.check(dict(command_tracking_valid=True, last_rx_seq=10, last_exec_seq=10,
                     rejected_commands=1), 10.31)

    def test_receive_and_execute_must_both_be_current_phase_and_fresh(self):
        p = CommandProgress(10.)
        p.record(10, 10.2)
        good = dict(command_tracking_valid=True, last_rx_seq=10, last_exec_seq=10)
        for bad in [dict(good, last_rx_seq=11), dict(good, last_exec_seq=9),
                    dict(good, command_tracking_valid=False)]:
            with self.assertRaises(DemoError):p.check(bad, 10.31)
        with self.assertRaises(DemoError):p.check(good, 10.51)

    def test_no_initial_ack_and_clock_reversal_cannot_run_forever(self):
        p = CommandProgress(10.)
        p.check({}, 10.1)
        for now in (9.9, 10.31):
            with self.assertRaises(DemoError):p.check({}, now)

    def test_acknowledgement_sequence_wrap_and_future_record(self):
        p = CommandProgress(10.)
        p.record(0xffffffff, 10.1)
        p.record(1, 10.29)
        ack = dict(command_tracking_valid=True, last_rx_seq=1, last_exec_seq=0xffffffff)
        p.check(ack, 10.31)
        p.record(2, 10.4)
        with self.assertRaises(DemoError):p.check(dict(ack, last_exec_seq=2), 10.31)

    def test_fixed_six_steps(self):
        plan = describe(DemoConfig())
        self.assertEqual(len(plan), 6)
        self.assertIn('0.5', plan[0])
        self.assertIn('0.5', plan[1])

    def test_nonfinite_and_out_of_envelope(self):
        for cfg in [DemoConfig(distance_m=float('nan')), DemoConfig(linear_m_s=.2),
                    DemoConfig(angular_rad_s=.3), DemoConfig(rotate_mdeg_s=100000)]:
            with self.assertRaises(DemoError):
                cfg.validate()

    def test_tray_whole_turn_avoids_illegal_360_target(self):
        self.assertEqual(tray_targets(0), [120000, 240000, 0])
        for start in range(-12566, 12566, 37):
            targets = tray_targets(start)
            current = (round(start * 180 / math.pi / 1000) * 1000) % 360000
            total = 0
            for target in targets:
                self.assertTrue(0 <= target <= 359000)
                route = (target - current) % 360000
                self.assertEqual(route, 120000)
                total += route
                current = target
            self.assertEqual(total, 360000)

    def test_final_orientation_alone_does_not_prove_whole_turn(self):
        check_tray_turn(100, 6383)
        for end in (100, -6183, 12666):
            with self.assertRaises(DemoError):
                check_tray_turn(100, end)

    def test_endpoint_requires_switch_not_only_height(self):
        m = state_fixture()['mechanism'][1]
        self.assertTrue(limit_complete(m, False))
        self.assertFalse(limit_complete(m, True))
        m['limit_bits'] = 0
        self.assertFalse(limit_complete(m, False))
        m['limit_bits'] = 3
        with self.assertRaises(DemoError):
            limit_complete(m, True)

    def test_result_requires_stop_and_hold(self):
        result = dict(reason=0, outcome=2, homed=True, position_valid=True,
                      stopped_confirmed=True, holding_verified=True, final_height_um=72000)
        check_result('lift', result, 72)
        for key in ('holding_verified', 'stopped_confirmed', 'position_valid', 'homed'):
            bad = dict(result, **{key: False})
            with self.assertRaises(DemoError):
                check_result('lift', bad, 72)

    def test_default_cli_never_imports_ros_or_creates_log(self):
        script = Path(__file__).resolve().parents[1] / 'tools/amr_function_demo.py'
        result = subprocess.run([sys.executable, str(script)], capture_output=True, text=True,
                                encoding='utf-8', env=dict(os.environ, PYTHONIOENCODING='utf-8'))
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn('未发送任何指令', result.stdout)


class OdomTests(unittest.TestCase):
    def test_reverse_progress_at_rotated_heading(self):
        t = OdomProgress(dict(x=1., y=2., yaw=math.pi/2, stamp=10.), direction=-1)
        self.assertAlmostEqual(t.update(dict(x=1., y=1.99, yaw=math.pi/2, stamp=10.1)), .01)

    def test_full_left_turn_unwraps_quaternion_heading(self):
        t = OdomProgress(dict(x=0., y=0., yaw=0., stamp=0.), turn=True)
        for i in range(1, 401):
            angle = i*2*math.pi/400
            t.update(dict(x=0., y=0., yaw=math.atan2(math.sin(angle), math.cos(angle)), stamp=i*.1))
        self.assertAlmostEqual(t.progress, 2*math.pi)

    def test_reset_jump_and_producer_gap_abort(self):
        for odom in [dict(x=.5, y=0., yaw=0., stamp=10.1),
                     dict(x=0., y=0., yaw=0., stamp=9.),
                     dict(x=0., y=0., yaw=0., stamp=11.)]:
            t = OdomProgress(dict(x=0., y=0., yaw=0., stamp=10.))
            with self.assertRaises(DemoError):
                t.update(odom)

    def test_duplicate_stamp_must_not_hide_changed_pose(self):
        t = OdomProgress(dict(x=0., y=0., yaw=0., stamp=10.))
        self.assertEqual(t.update(dict(t.start)), 0)
        with self.assertRaises(DemoError):
            t.update(dict(x=.01, y=0., yaw=0., stamp=10.))

    def test_wrong_direction_abort(self):
        t = OdomProgress(dict(x=0., y=0., yaw=0., stamp=10.))
        for i in range(1, 6):
            if i < 5:
                t.update(dict(x=-i*.005, y=0., yaw=0., stamp=10+i*.1))
            else:
                with self.assertRaises(DemoError):
                    t.update(dict(x=-i*.005, y=0., yaw=0., stamp=10+i*.1))


class GuardTests(unittest.TestCase):
    def test_lift_must_remain_at_upper_during_tray_rotation(self):
        state = state_fixture()
        state['mechanism'][1]['limit_bits'] = 1
        check_states(state, 10.1, moving='rotate', required_endpoint=True)
        state['mechanism'][1]['limit_bits'] = 0
        with self.assertRaises(DemoError):
            check_states(state, 10.1, moving='rotate', required_endpoint=True)

    def test_ready(self):
        check_states(state_fixture(), 10.1)

    def test_stale_state(self):
        with self.assertRaises(DemoError):
            check_states(state_fixture(), 11.)

    def test_safety_fault_charging_and_bad_odom(self):
        for group, field, value in [('safety', 'safety_latches', 1), ('safety', 'di_bits', 0x80),
                                     ('battery', 'charging', True), ('system', 'odom_valid', False),
                                     ('system', 'velocity_valid', False), ('mechanism', 'lift_fault_code', 4)]:
            state = state_fixture()
            state[group][1][field] = value
            with self.assertRaises(DemoError):
                check_states(state, 10.1)

    def test_nonrequested_axis_motion_aborts(self):
        state = state_fixture()
        state['mechanism'][1]['rotate_state'] = 2
        with self.assertRaises(DemoError):
            check_states(state, 10.1, moving='lift')

    def test_unhomed_lift_only_allowed_in_explicit_preparation(self):
        state = state_fixture()
        state['mechanism'][1]['lift_homed'] = False
        with self.assertRaises(DemoError):
            check_states(state, 10.1)
        check_states(state, 10.1, need_lift=False)


class HandoffStopTests(unittest.TestCase):
    def stop_fixture(self, acknowledge=True):
        bench=object.__new__(HandoffBench)
        clock=[10.]
        bench.seq=0;bench.sent=[];published=[]
        bench.command_type=SimpleNamespace
        bench.pub=SimpleNamespace(publish=lambda msg: published.append(msg))
        bench.node=SimpleNamespace(get_clock=lambda:SimpleNamespace(now=lambda:SimpleNamespace(to_msg=lambda:None)))
        def spin(*_):
            clock[0]+=.01
            sequence=bench.seq if acknowledge and clock[0]>=10.15 else 0
            bench.latest={'system':(clock[0],dict(velocity_valid=True,left_mm_s=0,right_mm_s=0,
                command_tracking_valid=True,last_rx_seq=bench.seq,last_exec_seq=sequence))}
        bench.spin=spin
        return bench,clock,published

    def test_single_stop_waits_for_both_wheel_ack_without_replacing_revision(self):
        bench,clock,published=self.stop_fixture()
        with patch('rk_handoff_bench.time.monotonic',side_effect=lambda:clock[0]):
            bench.stop_chassis()
        self.assertEqual(len(published),1)
        self.assertEqual((published[0].mode,published[0].enable,published[0].valid_for_ms),(0,False,200))
        self.assertGreaterEqual(clock[0],10.5)

    def test_actual_zero_does_not_substitute_for_stop_execution_ack(self):
        bench,clock,published=self.stop_fixture(acknowledge=False)
        with patch('rk_handoff_bench.time.monotonic',side_effect=lambda:clock[0]):
            with self.assertRaisesRegex(DemoError,'双轮执行回执'):
                bench.stop_chassis()
        self.assertEqual(len(published),1)


class FakeDemo(Demo):
    """Sequencing/failure injection only. It is not a robot physics test."""
    def __init__(self, fail_upper=False):
        self.cfg = DemoConfig()
        self.args = SimpleNamespace(prepare_lift_home=False, first_action_id=10000)
        self.latest = state_fixture()
        self.latest['system'][1]['last_rx_seq'] = 0
        self.latest['mechanism'][1]['rotate_position_mrad'] = 0
        self.clients = {k: SimpleNamespace(wait_for_server=lambda **_: True) for k in ('lift', 'rotate')}
        self.node = SimpleNamespace(destroy_node=lambda: None)
        self.ros = SimpleNamespace(shutdown=lambda: None)
        self.events, self.calls, self.armed = [], [], False
        self.fail_upper, self.cleaned = fail_upper, False

    def spin(self, *args, **kwargs): pass
    def guard(self, *args, **kwargs): pass
    def save(self): pass
    def event(self, kind, **data): self.events.append(dict(event=kind, **data))
    def cleanup(self): self.cleaned = True
    def chassis(self, name, **kwargs): self.calls.append(('chassis', name))
    def action(self, axis, target, **kwargs):
        self.calls.append((axis, target))
        if axis == 'lift' and target == 72 and self.fail_upper:
            raise DemoError('injected limit not reached')
        m = self.latest['mechanism'][1]
        if axis == 'lift':
            m['limit_bits'] = 1 if target == 72 else 2
        else:
            m['rotate_position_mrad'] += round(2*math.pi/3*1000)


class SequenceTests(unittest.TestCase):
    @patch('builtins.input', return_value='START')
    def test_local_start_refreshes_every_domain_before_age_checks(self, _):
        demo = FakeDemo()
        spins = []
        demo.spin = lambda *a, **kw: spins.append((a, kw))
        demo.run()
        self.assertEqual(spins[1], ((1,), {'checked': False}))

    def test_aborted_action_without_stop_evidence_is_not_safely_cleaned(self):
        demo = FakeDemo()
        demo.active = dict(result=SimpleNamespace(done=lambda: True,
            result=lambda: SimpleNamespace(result=SimpleNamespace(stopped_confirmed=False,
                                                                  holding_verified=False))))
        demo.send_velocity = lambda: None
        demo.stop_chassis = lambda **_: None
        Demo.cleanup(demo)
        self.assertTrue(demo.events[-1]['physical_estop_required'])

    @patch('builtins.input', return_value='START')
    def test_all_steps_in_order(self, _):
        demo = FakeDemo()
        demo.run()
        self.assertEqual(demo.calls[3:], [('lift', 72), ('rotate', 120000),
                                         ('rotate', 240000), ('rotate', 0), ('lift', 0)])
        self.assertEqual(demo.events[-1]['event'], 'demo_completed')

    @patch('builtins.input', return_value='START')
    def test_failure_never_starts_next_axis_and_calls_cleanup(self, _):
        demo = FakeDemo(fail_upper=True)
        with self.assertRaises(DemoError): demo.run()
        self.assertEqual(demo.calls[-1], ('lift', 72))
        self.assertTrue(demo.cleaned)
        self.assertNotIn(('rotate', 120000), demo.calls)

    @patch('builtins.input', return_value='no')
    def test_no_local_start_means_no_movement(self, _):
        demo = FakeDemo()
        with self.assertRaises(DemoError): demo.run()
        self.assertFalse(demo.calls)
        self.assertFalse(demo.cleaned)


if __name__ == '__main__':
    unittest.main()
