import sys
import struct
import unittest
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
from stop_timing_read import decode,FIELDS


def blob(**changes):
    row=dict.fromkeys(FIELDS,0)
    row.update(magic=0x53544D52,version=1,bytes=120,state=3,flags=15,reason=2,
        reference_at=1000,event_observed_at=2000,left_zero_at=1500,right_zero_at=1600,
        near_zero_started_at=10000,near_zero_confirmed_at=110000)
    row.update(changes)
    return struct.pack('<30I',*(row[k]&0xffffffff for k in FIELDS))


class ReadTests(unittest.TestCase):
    def test_complete_exact_local(self):
        result=decode(blob())
        self.assertTrue(result['complete'] and result['coherent'])
        self.assertEqual(result['relative_us']['left_zero_admission_us'],500)

    def test_wrap_and_negative_ambiguity(self):
        result=decode(blob(reference_at=0xfffffff0,event_observed_at=10,left_zero_at=20,
            right_zero_at=21,near_zero_started_at=40,near_zero_confirmed_at=100040))
        self.assertEqual(result['relative_us']['left_zero_admission_us'],36)
        result=decode(blob(flags=11,reference_at=2000,left_zero_at=1500))
        self.assertFalse(result['reference_exact_local'])
        self.assertIsNone(result['coherent'])
        self.assertEqual(result['relative_us']['left_zero_admission_us'],-500)

    def test_incomplete_not_success(self):
        result=decode(blob(state=4,flags=1))
        self.assertFalse(result['complete'])
        self.assertNotIn('stable_zero_confirmed_us',result['relative_us'])

    def test_bad_abi_size_and_unfrozen(self):
        for data in (blob()[:-1],blob(version=2),blob(magic=0),blob(state=2)):
            with self.assertRaises(ValueError):
                decode(data)

    def test_signed_feedback_and_incoherent_exact_reference(self):
        result=decode(blob(left_mm_s=-9,left_zero_at=900))
        self.assertEqual(result['record']['left_mm_s'],-9)
        self.assertFalse(result['coherent'])


if __name__=='__main__':
    unittest.main()
