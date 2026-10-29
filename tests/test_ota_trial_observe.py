"""No device: reject corrupt/torn/unsupported handoff before reading app RAM."""
import sys,unittest,struct,zlib
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
from ota_trial_observe import decode

def frame():
    b=bytearray(64);b[:4]=b'HOF2'
    for n,v in [(4,2),(8,1),(12,2),(16,6),(20,1024),(24,123),(28,3),(32,401),(36,0x08010000),(44,1)]:struct.pack_into('<I',b,n,v)
    struct.pack_into('<I',b,60,zlib.crc32(b[:60]));return b

class Tests(unittest.TestCase):
    def test_good_frame(self):
        d=decode(frame());self.assertTrue(d['valid']);self.assertEqual((d['kind'],d['version'],d['entered']),(1,3,1))
    def test_torn_corrupt_and_length(self):
        b=frame();b[24]^=1
        for raw in [b,bytes(64),frame()[:63],frame()+b'x']:self.assertFalse(decode(raw)['valid'])
    def test_rehashed_invalid_schema_fields(self):
        for n,v in [(8,4),(44,2),(48,1),(32,400),(36,0x08000000),(20,511),(20,458753)]:
            b=frame();struct.pack_into('<I',b,n,v);struct.pack_into('<I',b,60,zlib.crc32(b[:60]));self.assertFalse(decode(b)['valid'])

if __name__=='__main__':unittest.main()
