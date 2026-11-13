"""Read-only resource probe and deployment invariants."""
import json
from pathlib import Path
import sys
import tarfile
import tempfile
import unittest
import hashlib
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from rk3576.recorder.host_probe import HostProbe
from rk3576.recorder.engine import Engine
from rk3576.recorder.storage import Store

class HostTests(unittest.TestCase):
    def test_proc_cpu_and_agent_identity(self):
        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory);(root/'net').mkdir();(root/'42').mkdir()
            (root/'stat').write_text('cpu 10 0 10 80 0 0 0 0\n')
            (root/'meminfo').write_text('MemTotal: 1000 kB\nMemAvailable: 600 kB\n')
            (root/'loadavg').write_text('1 2 3 1/1 5')
            (root/'net/dev').write_text('head\nhead\neth0: '+' '.join(['0']*16))
            (root/'42/comm').write_text('micro_ros_agent\n')
            (root/'42/stat').write_text('42 (micro_ros_agent) '+' '.join(['0']*19+['123']))
            (root/'42/cgroup').write_text('0::/docker/'+64*'a')
            probe=HostProbe(root);first=probe.collect(10**10,root)
            self.assertTrue(first['agent_scan_complete']);self.assertEqual(first['agents'][0]['start_ticks'],123)
            self.assertFalse(first['cpu_valid'])
            (root/'stat').write_text('cpu 20 0 20 160 0 0 0 0\n')
            second=probe.collect(11*10**9,root)
            self.assertTrue(second['agent_scan_complete']);self.assertEqual(second['cpu_busy_permille'],200)
            (root/'42/comm').write_text('something_else')
            self.assertEqual(probe.collect(20*10**9,root)['agents'],[])

    def test_incident_export_hashes_every_payload(self):
        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory);s=Store(root/'history')
            try:
                s.append('state',{},10**9,10**9)
                ident=s.trigger('TEST',10**9,10**9)
                s.finish_incident(31*10**9)
                s.export(root/'export.tar.gz',ident)
                with tarfile.open(root/'export.tar.gz') as archive:
                    manifest=json.load(archive.extractfile('export-sha256.json'))
                    self.assertIn('incident-summary.json',manifest)
                    self.assertEqual(set(manifest),set(archive.getnames())-{'export-sha256.json'})
                    for name,digest in manifest.items():self.assertEqual(hashlib.sha256(archive.extractfile(name).read()).hexdigest(),digest)
            finally:s.close()

    def test_schema_reuse_refused_without_lock_leak(self):
        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory);(root/'schema.json').write_text('{}')
            with self.assertRaises(ValueError):Engine(root)
            s=Store(root);s.close()

    def test_same_schema_survives_recorder_restart(self):
        with tempfile.TemporaryDirectory() as directory:
            first=Engine(directory);first.close()
            second=Engine(directory);second.close()

if __name__=='__main__':unittest.main()
