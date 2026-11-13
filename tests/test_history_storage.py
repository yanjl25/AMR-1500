"""Storage crash, retention, incident and acknowledgement invariants."""
import json
from pathlib import Path
import sys
import tempfile
import unittest
import zlib
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from rk3576.recorder.storage import Store,QuotaError,read_chunks,DAY,MAGIC


class HistoryTests(unittest.TestCase):
    def setUp(self):
        self.tmp=tempfile.TemporaryDirectory();self.root=Path(self.tmp.name)/'history'
        self.s=Store(self.root)

    def tearDown(self):
        try:self.s.close()
        except (QuotaError,AttributeError):pass
        self.tmp.cleanup()

    def tick(self,sec,kind='state',data=None,high=False):
        return self.s.append(kind,{'v':sec} if data is None else data,int(sec*10**9),int((1700000000+sec)*10**9),high_rate=high,clock_trusted=True)

    def test_continuous_rotation_and_roundtrip(self):
        self.s.segment_ns=2*10**9
        for n in range(6):self.tick(n);self.s.flush()
        self.s.close_segment()
        rows=[r for p in self.root.glob('continuous-*.amrl') for chunk in read_chunks(p) for r in chunk]
        self.assertEqual(sorted(r['data']['v'] for r in rows),list(range(6)))

    def test_pre_window_survives_ring_overwrite_and_post_completion(self):
        for n in range(80):self.tick(n,high=True)
        ident=self.s.trigger('LOSS',79*10**9,(1700000000+79)*10**9)
        for n in range(80,111):self.tick(n,high=True)
        row=self.s.db.execute('SELECT path,complete FROM incidents WHERE id=?',(ident,)).fetchone()
        self.assertEqual(row[1],1)
        values=[r['data']['v'] for ch in read_chunks(self.root/row[0]) for r in ch if r['kind']=='state']
        self.assertEqual(values[0],19);self.assertEqual(values[-1],109)

    def test_overlapping_faults_share_window_keep_triggers(self):
        self.tick(1);ident=self.s.trigger('a',10**9,1700000001*10**9)
        self.tick(5);self.assertEqual(ident,self.s.trigger('b',5*10**9,1700000005*10**9))
        self.tick(36)
        raw=self.s.db.execute('SELECT triggers,complete FROM incidents').fetchone()
        self.assertEqual([r['code'] for r in json.loads(raw[0])['triggers']],['a','b'])
        self.assertEqual(raw[1],1)

    def test_short_startup_and_memory_pressure_are_explicit(self):
        self.s.ring_limit=700
        for n in range(8):self.tick(n,high=True)
        self.s.trigger('short',7*10**9,1700000007*10**9)
        self.assertLess(self.s.active['pre_available_ns'],60*10**9)
        self.assertGreater(self.s.active['ring_overwritten'],0)
        self.assertLessEqual(self.s.ring_used,700)

    def test_torn_tail_keeps_verified_prefix(self):
        self.tick(1);self.s.flush();self.s.close_segment()
        path=next(self.root.glob('continuous-*.amrl'))
        with path.open('ab') as f:f.write(b'broken')
        self.s.recover()
        self.assertEqual(self.s.db.execute('SELECT corrupt FROM segments WHERE path=?',(path.name,)).fetchone()[0],1)
        self.assertIn(path.name,self.s.corrupt)
        self.assertTrue(path.exists())

    def test_corrupt_index_rebuilt_with_evidence_dedup(self):
        ack=self.s.persist_evidence('0123456789abcdef',1,b'abc',1,1700000000*10**9)
        self.assertEqual(ack,('0123456789abcdef',1))
        self.s.close();(self.root/'index.sqlite').write_bytes(b'not sqlite')
        self.s=Store(self.root)
        self.assertEqual(self.s.persist_evidence(*ack,b'abc',2,1700000001*10**9),ack)
        self.assertEqual(len(list(self.root.glob('evidence-*'))),1)

    def test_incident_index_rebuild(self):
        self.tick(1);self.s.trigger('first',10**9,1700000001*10**9);self.tick(32)
        self.s.db.execute('DELETE FROM incidents');self.s.db.commit();self.s.recover()
        self.assertEqual(self.s.db.execute('SELECT COUNT(*) FROM incidents WHERE complete=1').fetchone()[0],1)

    def test_retention_exact_boundary_and_untrusted_clock(self):
        self.tick(1);self.tick(2);self.s.flush();self.s.close_segment()
        latest=(1700000000+2)*10**9
        self.assertEqual(self.s.cleanup(latest+7*DAY-1),0)
        self.s.clock_trusted=False;self.assertEqual(self.s.cleanup(latest+8*DAY),0)
        self.s.clock_trusted=True;self.assertEqual(self.s.cleanup(latest+7*DAY),1)

    def test_clock_jump_disables_cleanup_and_is_logged(self):
        self.tick(1);self.s.append('state',{},2*10**9,1800000000*10**9,clock_trusted=True)
        self.assertFalse(self.s.clock_trusted)
        self.assertTrue(any(r['kind']=='clock_jump' for r in self.s.pending))
        self.s.append('state',{},3*10**9,1800000001*10**9,clock_trusted=True)
        self.assertFalse(self.s.clock_trusted)
        self.assertTrue(self.s.clock_invalidated)

    def test_quota_keeps_young_data_and_never_acknowledges_unwritten_evidence(self):
        self.tick(1);self.s.flush();before=list(self.root.glob('*.amrl*'))
        self.s.quota=self.s.usage()+1024;self.s.reserve=100
        with self.assertRaises(QuotaError):self.s.persist_evidence('0123456789abcdef',2,b'abc',2,1700000002*10**9)
        self.assertEqual(self.s.db.execute('SELECT COUNT(*) FROM evidence').fetchone()[0],0)
        self.assertTrue(all(p.exists() for p in before))

    def test_export_manifest_and_refuse_in_quota_copy(self):
        self.tick(1)
        with self.assertRaises(ValueError):self.s.export(self.root/'export.tar.gz')
        target=Path(self.tmp.name)/'export.tar.gz';manifest=self.s.export(target)
        self.assertTrue(target.exists());self.assertIn('index.sqlite',manifest)

    def test_record_and_compression_bounds(self):
        with self.assertRaises(ValueError):self.tick(1,data={'too_big':'x'*8193})
        with self.assertRaises(ValueError):self.tick(1,data={'bad':float('nan')})
        self.tick(2)
        with self.assertRaises(ValueError):self.tick(1)

    def test_late_fault_copies_old_low_rate_pre_window(self):
        for n in range(181):self.tick(n)
        self.s.flush();self.s.close_segment()
        # Event at90s arrives at180s: high-rate memory covers120..180 only.
        ident=self.s.trigger('late',90*10**9,1700000090*10**9)
        self.assertEqual(self.s.active['pre_available_ns'],0)
        self.assertEqual(self.s.active['pre_low_available_ns'],60*10**9)
        self.tick(211)
        path=self.s.db.execute('SELECT path FROM incidents WHERE id=?',(ident,)).fetchone()[0]
        rows=[r for chunk in read_chunks(self.root/path) for r in chunk if r['kind']=='state']
        self.assertEqual(rows[0]['data']['v'],30)
        self.assertEqual(len([r for r in rows if r['data']['v']==160]),1)

    def test_proven_age_accumulates_across_reboots_without_wall_clock(self):
        self.tick(1);self.s.flush();self.s.close_segment();self.s.clock_trusted=False
        self.assertEqual(self.s.cleanup(0,4*DAY+10**9),0)
        self.s.host_boot='second-host-boot'
        self.assertEqual(self.s.cleanup(0,0),0)
        self.assertEqual(self.s.cleanup(0,3*DAY),1)


if __name__=='__main__':unittest.main()
