"""Offline schema, short enum, unsigned padding and units checks for node4."""
import sys,unittest
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
from rotate_drive_audit_read import LABELS,EXPECTED,decode_rotate,assess

class RotaryEvidence(unittest.TestCase):
    def test_decode_24_fields_and_short_enums(self):
        for width in (1,2,4):
            offsets=dict(index=0,subindex=2,expected_size=3,actual_size=4,completed=5,valid=6,
                         rc=8,raw_value=12,abort=16,requested_at=20,received_at=24)
            desc=dict(bytes=680,row_bytes=28,offsets=dict(generation=0,enabled=4,complete=5,next=6,node_id=7,samples=8),
                      row_offsets=offsets,row_sizes=dict(rc=width))
            raw=bytearray(680);raw[:4]=(2).to_bytes(4,'little');raw[4:8]=bytes([1,1,24,4])
            for i,(idx,sub,size) in enumerate(EXPECTED):
                base=8+i*28;raw[base:base+2]=idx.to_bytes(2,'little')
                raw[base+2:base+7]=bytes([sub,size,0,1,0])
                raw[base+8:base+8+width]=(-10).to_bytes(width,'little',signed=True)
            parsed=decode_rotate(raw,desc)
            self.assertEqual(parsed['node_id'],4);self.assertEqual(parsed['next'],24)
            self.assertEqual([r['label'] for r in parsed['samples']],LABELS)
            self.assertTrue(all(r['rc']==-10 and not r['valid'] for r in parsed['samples']))
            raw[8:10]=(0x9999).to_bytes(2,'little')
            with self.assertRaises(ValueError):decode_rotate(raw,desc)
    def make(self,values):
        return dict(samples=[dict(label=k,raw_value=v,valid=True) for k,v in values.items()])
    def test_limits_not_motion_permission(self):
        a=assess(self.make(dict(max_motor_speed_rpm=5001,max_profile_speed_raw=89478484,
                              mode_request_raw=3,mode_actual_raw=3,target_velocity_raw=0,actual_velocity_raw=0)))
        self.assertTrue(a['limits_compatible_with_100_deg_s'])
        self.assertAlmostEqual(a['required']['100']['drive_rpm'],588.1083170572916)
        self.assertTrue(a['mode_is_profile_velocity'] and a['target_zero'])
        self.assertFalse(a['ready_for_motion'])
    def test_missing_zero_or_low_limits_not_pass(self):
        self.assertIsNone(assess(self.make({}))['limits_compatible_with_100_deg_s'])
        for limit in (0,500):
            a=assess(self.make(dict(max_motor_speed_rpm=limit,max_profile_speed_raw=89478484)))
            self.assertFalse(a['limits_compatible_with_100_deg_s'])
        a=assess(self.make(dict(max_motor_speed_rpm=5001,max_profile_speed_raw=100)))
        self.assertFalse(a['limits_compatible_with_100_deg_s'])
if __name__=='__main__':unittest.main()
