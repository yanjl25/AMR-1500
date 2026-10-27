import importlib.util
import struct
import unittest
from pathlib import Path
import sys
tools=Path(__file__).resolve().parents[1]/'tools'
sys.path.insert(0,str(tools))
spec=importlib.util.spec_from_file_location('gap_read',tools/'odom_gap_read.py')
module=importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)
class GapReadTest(unittest.TestCase):
    def row(self):
        r={name:0 for name in module.FIELDS}
        r.update(state=4,gap_at=60000000,invalid_at=60090000,resume_at=65000000,done_at=75000000,invalid_gap_ticks=4900,last_fault=6)
        return r
    def test_completed_and_signed_decode(self):
        r=self.row();r['before_x']=r['after_x']=-123
        raw=struct.pack('<'+'I'*len(module.FIELDS),*(r[k]&0xffffffff for k in module.FIELDS))
        self.assertEqual(module.decode(raw),r)
        self.assertTrue(all(module.validate(r).values()))
    def test_recovery_cannot_claim_valid(self):
        r=self.row();r['unexpected_valid_ticks']=1
        self.assertFalse(module.validate(r)['sticky_invalid'])
        r=self.row();r['after_x']=1
        self.assertFalse(module.validate(r)['pose_frozen'])
        r=self.row();r['state']=5
        self.assertFalse(module.validate(r)['completed'])
    def test_late_invalid_and_clock_wrap(self):
        r=self.row();r['invalid_at']=r['gap_at']+102001
        self.assertFalse(module.validate(r)['invalidated_within_102ms'])
        r=self.row()
        for k in ('gap_at','invalid_at','resume_at','done_at'):
            r[k]=(r[k]+0xffffffff-61000000)&0xffffffff
        self.assertTrue(all(module.validate(r).values()))
if __name__=='__main__':unittest.main()
