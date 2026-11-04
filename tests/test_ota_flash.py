import copy
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch
sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'tools'))
import ota_flash as f


def sample():
    return dict(firmware_matches=True, samples=[dict(running=True,
        observed_us=dict(supervisor=10000, snapshot=10000, lift=10000, rotate=10000),
        supervisor=dict(enabled=True, have_sample=True, decision=dict(permits=0), stamp=10000),
        snapshot=dict(safety=dict(sampled=True, io_valid=True, estop=True, di_bits=128, stamp=10000),
                      velocity=dict(sampled=True, converted=True, left=0, right=0, left_stamp=10000, right_stamp=10000)),
        **{key: dict(drive_target=0, output_fault=False, feedback=dict(position_valid=True,
             stopped_confirmed=True, holding_verified=True, velocity=0, faults=0, sampled_at=10000))
           for key in ('lift', 'rotate')})])


class Tests(unittest.TestCase):
    def test_reset_clock_sample_restores_clock_and_never_drives_pins(self):
        class Target:
            clock=0
            high=True
            writes=[]
            def is_running(self):return False
            def read32(self,a):return self.clock if a==0x40023830 else (128 if self.high and a==0x40021810 else 0)
            def write32(self,a,v):self.writes.append((a,v));self.clock=v
        t=Target();t.writes=[];f.assert_estop(t)
        self.assertEqual(t.writes,[(0x40023830,64),(0x40023830,0)]);self.assertEqual(t.clock,0)
        t=Target();t.writes=[];t.high=False
        with self.assertRaises(RuntimeError):f.assert_estop(t)
        self.assertEqual(t.clock,0);self.assertTrue(all(a==0x40023830 for a,v in t.writes))

    def test_fresh_held_and_reject_permission_estop_speed_reference_staleness(self):
        f.held(sample())
        bad = sample(); bad['firmware_matches'] = False
        with self.assertRaises(RuntimeError): f.held(bad)
        for path, value in [(('supervisor', 'decision', 'permits'), 1),
                            (('snapshot', 'safety', 'di_bits'), 0),
                            (('snapshot', 'velocity', 'left'), 1),
                            (('snapshot', 'velocity', 'right_stamp'), 0xfff00000),
                            (('lift', 'feedback', 'holding_verified'), False),
                            (('rotate', 'feedback', 'position_valid'), False)]:
            bad = sample(); at = bad['samples'][0]
            for key in path[:-1]: at = at[key]
            at[path[-1]] = value
            with self.subTest(path=path), self.assertRaises(RuntimeError): f.held(bad)

    def test_offline_policy_rejects_write_capable_and_wrong_type(self):
        good = dict(kind='migration_draft', application_policy='integration-query', boot_abi=2,
                    network_query_only=True, network_reset_allowed=False, baseline_version=1)
        for key, value in [('application_policy', 'migration'), ('network_reset_allowed', True),
                           ('boot_abi', 1), ('kind', 'rescue_capture')]:
            bad = copy.copy(good); bad[key] = value
            with patch.object(f, 'bundle_info', side_effect=[bad, good, dict(kind='rescue_capture')]):
                with self.assertRaises(RuntimeError): f.offline(Path('a'), Path('b'), Path('c'))

    def test_bundle_info_uses_manifest_only_after_verification(self):
        with tempfile.TemporaryDirectory() as tmp:
            p=Path(tmp); (p/'交付清单.json').write_text('{"application_policy":"integration-query"}',encoding='utf-8')
            with patch.object(f,'verify',return_value=dict(result='PASS',kind='migration_draft')) as verify:
                self.assertEqual(f.bundle_info(p)['application_policy'],'integration-query');verify.assert_called_once_with(p)
            with patch.object(f,'verify',side_effect=ValueError('bad digest')):
                with self.assertRaises(ValueError):f.bundle_info(p)

    def test_explicit_maintenance_upload_plan_still_denies_stage_and_reset(self):
        old = dict(kind='migration_draft', application_policy='integration-query', boot_abi=2,
                   network_query_only=True, network_reset_allowed=False, baseline_version=1)
        new = dict(old, application_policy='integration-upload', network_query_only=False,
                   network_upload_allowed=True, network_stage_allowed=False, baseline_version=2)
        with patch.object(f,'bundle_info',side_effect=[new,old,dict(kind='rescue_capture')]):
            plan=f.offline(Path('a'),Path('b'),Path('c'))
        self.assertEqual(plan['new_application_policy'],'integration-upload')
        self.assertFalse(plan['other_nor_written'])
        for key,value in [('network_stage_allowed',True),('network_reset_allowed',True),('network_upload_allowed',False)]:
            with patch.object(f,'bundle_info',side_effect=[dict(new,**{key:value}),old,dict(kind='rescue_capture')]):
                with self.assertRaises(RuntimeError):f.offline(Path('a'),Path('b'),Path('c'))

    def test_command_is_failure_first_and_preserves_log(self):
        with tempfile.TemporaryDirectory() as tmp:
            out = Path(tmp)/'failed.log'
            with patch.object(f.subprocess, 'run', side_effect=subprocess.CalledProcessError(2, 'tool')) as run:
                with self.assertRaises(subprocess.CalledProcessError): f.command('tool.py', ['--out', 'x'], out)
                self.assertEqual(run.call_count, 1)
                self.assertTrue(run.call_args.kwargs['check'])
            self.assertTrue(out.exists())
            with self.assertRaises(FileExistsError): f.command('tool.py', [], out)

    def test_default_plan_has_no_hardware_or_child_process(self):
        with tempfile.TemporaryDirectory() as tmp:
            out = Path(tmp)/'new'
            args = ['ota_flash.py', '--draft', 'a', '--installed-draft', 'b', '--rescue', 'c', '--out', str(out)]
            with patch.object(sys, 'argv', args), patch.object(f, 'offline', return_value={}), \
                 patch.object(f, 'backup') as backup, patch.object(f, 'command') as command:
                f.main(); backup.assert_not_called(); command.assert_not_called()
            self.assertEqual(json.loads((out/'result.json').read_text())['status'], 'offline_plan_only')
            with patch.object(sys, 'argv', args), self.assertRaises(SystemExit): f.main()

    def test_explicit_startup_completion_never_reflashes_or_overwrites_failure(self):
        with tempfile.TemporaryDirectory() as tmp:
            out=Path(tmp)
            failure={'failed_after':'internal_written','plan':{}}
            (out/'result.json').write_text(json.dumps(failure))
            (out/'internal-install.json').write_text(json.dumps({'status':'PASS_programmed_verified_left_halted'}))
            (out/'backup.json').write_text('{"options_raw":"00"}')
            args=['ota_flash.py','--draft','a','--installed-draft','b','--rescue','c','--out',str(out),'--complete-startup']
            with patch.object(sys,'argv',args),patch.object(f,'offline',return_value={}), \
                 patch.object(f,'resume') as resume,patch.object(f,'backup') as backup, \
                 patch.object(f,'command') as command,patch('startup_read.capture',return_value=sample()):
                f.main();resume.assert_called_once();backup.assert_not_called();command.assert_not_called()
            self.assertEqual(json.loads((out/'result.json').read_text()),failure)
            self.assertTrue(json.loads((out/'startup-completion-result.json').read_text())['status'].startswith('PASS'))


if __name__ == '__main__': unittest.main()
