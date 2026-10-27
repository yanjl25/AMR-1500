"""Offline regressions for signed enum width in target SWD evidence decoding."""
import sys, unittest
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools'))
from lift_drive_audit_read import decode

class EvidenceDecode(unittest.TestCase):
    def test_arm_short_enum_and_full_enum(self):
        for width in (1, 2, 4):
            with self.subTest(enum_bytes=width):
                fields = dict(index=0, subindex=2, expected_size=3, actual_size=4,
                              completed=5, valid=6, rc=8, raw_value=12, abort=16,
                              requested_at=20, received_at=24)
                description = dict(bytes=568, row_bytes=28,
                    offsets=dict(generation=0, enabled=4, complete=5, next=6, samples=8),
                    row_offsets=fields, row_sizes=dict(rc=width))
                raw = bytearray(description['bytes']); raw[:4]=(7).to_bytes(4,'little')
                raw[4:7]=bytes([1,1,20])
                for slot in range(20):
                    base=8+slot*28
                    raw[base:base+2]=(0x6410).to_bytes(2,'little')
                    raw[base+2:base+7]=bytes([0x17,1,0,1,0])
                    raw[base+8:base+8+width]=(-10).to_bytes(width,'little',signed=True)
                    raw[base+12:base+16]=(0xFFFFFFFF).to_bytes(4,'little')
                    raw[base+16:base+20]=(0x06020000).to_bytes(4,'little')
                result=decode(raw, description)
                self.assertEqual(result['generation'],7)
                self.assertTrue(result['complete'])
                self.assertEqual(len(result['samples']),20)
                for row in result['samples']:
                    self.assertEqual(row['rc'],-10)
                    self.assertEqual(row['raw_value'],0xFFFFFFFF)
                    self.assertEqual(row['abort'],0x06020000)
                    self.assertTrue(row['completed']); self.assertFalse(row['valid'])

if __name__=='__main__':unittest.main()
