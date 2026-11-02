import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import Mock

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools'))
import ota_query_check as check


class Checks(unittest.TestCase):
    def test_error_stops_without_retry_and_keeps_output(self):
        with tempfile.TemporaryDirectory() as folder:
            out=Path(folder)/'result.jsonl'
            runner=Mock(return_value=subprocess.CompletedProcess([],1,'partial response','actual rejection'))
            self.assertFalse(check.run_checks(out,check.command(),1,2,runner=runner))
            runner.assert_called_once()
            rows=[json.loads(x) for x in out.read_text(encoding='utf-8').splitlines()]
            self.assertEqual(rows[1]['stderr'],'actual rejection')
            self.assertEqual(rows[1]['stdout'],'partial response')
            self.assertEqual(rows[-1]['failed_index'],1)
            with self.assertRaises(FileExistsError):check.run_checks(out,[],1,2,runner=runner)
            runner.assert_called_once()

    def test_timeout_partial_output_and_identity_failure(self):
        for error in [subprocess.TimeoutExpired([],1,output=b'partial',stderr=b'why'),
                      None]:
            with tempfile.TemporaryDirectory() as folder:
                out=Path(folder)/'result.jsonl'
                runner=Mock(side_effect=error) if error else Mock(return_value=subprocess.CompletedProcess([],0,'{}',''))
                self.assertFalse(check.run_checks(out,check.command(),1,2,runner=runner))
                runner.assert_called_once()
                row=json.loads(out.read_text(encoding='utf-8').splitlines()[1])
                if error:self.assertEqual((row['stdout'],row['stderr']),('partial','why'))
                else:self.assertIn('identity/state mismatch',row['error'])

    def test_valid_queries_are_bounded_and_only_use_query(self):
        q=dict(active_version=1,active_crc32=2,persistent_state=1,candidate_bytes=0,
               interface=401,boot_abi=2,board_class=0xf4070001,app_base=0x08010000,capabilities=1)
        runner=Mock(return_value=subprocess.CompletedProcess([],0,json.dumps(q),''));sleeper=Mock()
        with tempfile.TemporaryDirectory() as folder:
            out=Path(folder)/'result.jsonl'
            self.assertTrue(check.run_checks(out,check.command(),1,2,count=3,runner=runner,sleeper=sleeper))
            self.assertEqual(runner.call_count,3);self.assertEqual(sleeper.call_count,2)
            self.assertEqual(json.loads(out.read_text().splitlines()[-1])['passed'],3)
        self.assertEqual(check.command()[-2:],['call','query'])
        self.assertIn('BatchMode=yes',check.command('neardi@192.168.58.2'))
        self.assertIn('BatchMode=no',check.command('neardi@192.168.58.2',interactive=True))
        for bad in ['-oProxyCommand=x','x;echo x','x$(whoami)']:
            with self.assertRaises(ValueError):check.command(bad)
            with self.assertRaises(ValueError):check.command(container=bad)


if __name__=='__main__':unittest.main()
