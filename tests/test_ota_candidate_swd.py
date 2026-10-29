"""No USB: candidate writer boundaries/transactions and real C journal planner."""
import sys,unittest,tempfile,subprocess,struct,json
from pathlib import Path
from types import SimpleNamespace
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
from ota_candidate_swd import Writer,bounds,metadata
from ota_migration import baseline_record
from ota_package import build
CORE=Path(sys.argv.pop(1)) if len(sys.argv)>1 else None

class FakeAP:
    _reg_offset=0
    def __init__(self,t):self.t=t;self.csw=0x23000012
    def read_reg(self,a,now=True):return self.csw if a==0 else lambda:0xffff
    def write_reg(self,a,v):
        if a==0:self.csw=v
        if a==12:self.t.frame.extend(v.to_bytes(2,'big'))
class Fake:
    def __init__(self):
        self.memory=bytearray(b'\xff'*0x100000);self.frame=[];self.frames=[];self.wel=False;self.deny=False;self.corrupt=False
        self.selected_core=SimpleNamespace(ap=FakeAP(self))
    def write32(self,a,v):
        if v==1<<19:self.frame=[]
        elif v==1<<3:
            self.frames.append(bytes(self.frame))
            if self.frame==[6]:self.wel=not self.deny
            elif self.frame and self.frame[0] in (2,0x20):
                assert self.wel
                p=int.from_bytes(bytes(self.frame[1:4]),'big')-0x700000
                if self.frame[0]==2:
                    for n,b in enumerate(self.frame[4:]):self.memory[p+n]&=b
                else:self.memory[p:p+4096]=b'\xff'*4096
                self.wel=False
    def read16(self,a):return 0
class Model(Writer):
    def __init__(self,t):self.t=t;self.audit={'transactions':[]}
    def mode8(self):pass
    def mode16(self):pass
    def wait(self,*a):pass
    def word(self,v):self.t.frame.extend(v.to_bytes(2,'big'))
    def byte(self,v):self.t.frame.append(v);return 0xff
    def read(self,op,n,address=None):return bytes([2 if self.t.wel else 0]) if op==5 else bytes(n)
    def read_all(self,a,n):
        return bytes(n) if self.t.corrupt else bytes(self.t.memory[a-0x700000:a-0x700000+n])

class Tests(unittest.TestCase):
    def test_boundaries_and_page_rejection(self):
        for a,n in [(0x6fffff,1),(0x800000,1),(0x7fffff,2),(0x700000,0)]:
            with self.assertRaises(ValueError):bounds(a,n)
        t=Fake();w=Model(t)
        for a,d in [(0x7020ff,b'xx'),(0x702000,b'x'),(0x702000,b'x'*258)]:
            with self.assertRaises(ValueError):w.page(a,d)
        self.assertFalse(t.frames)
    def test_fast_write_wire_order_and_csw_restore(self):
        t=Fake();w=Model(t);saved=t.selected_core.ap.csw
        w.page(0x702000,bytes(range(256)))
        self.assertEqual(t.frames,[b'\x06',b'\x02\x70\x20\x00'+bytes(range(256))])
        self.assertEqual(t.selected_core.ap.csw,saved)
        w.erase(0x702000);self.assertEqual(w.read_all(0x702000,4096),b'\xff'*4096)
    def test_wel_and_readback_fail_closed(self):
        t=Fake();t.deny=True
        with self.assertRaises(RuntimeError):Model(t).page(0x702000,b'xy')
        self.assertEqual(t.frames,[b'\x06'])
        t=Fake();t.corrupt=True
        with self.assertRaises(RuntimeError):Model(t).page(0x702000,b'xy')
    def test_real_c_stage_and_reject(self):
        self.assertIsNotNone(CORE)
        with tempfile.TemporaryDirectory() as tmp:
            p=Path(tmp);image=bytearray(512);struct.pack_into('<II',image,0,0x2001ff80,0x08010101)
            seed=b''.join(baseline_record(image,1,g)+b'\xff'*(4096-128) for g in (0,1))
            (p/'seed').write_bytes(seed);(p/'pkg').write_bytes(build(image,2))
            cmd=[str(CORE),'--plan-stage',str(p/'seed'),str(p/'pkg'),str(p/'out')]
            self.assertEqual(subprocess.run(cmd,capture_output=True).returncode,0)
            m=metadata(CORE,p/'out');self.assertEqual((m['slot'],m['generation'],m['state'],m['candidate_version']),(0,2,2,2))
            self.assertEqual((p/'out').read_bytes()[4096:],seed[4096:])
            self.assertNotEqual(subprocess.run(cmd,capture_output=True).returncode,0)
            (p/'out').unlink();(p/'pkg').write_bytes(build(image,1))
            self.assertNotEqual(subprocess.run(cmd,capture_output=True).returncode,0)
            bad=bytearray(build(image,2));bad[-1]^=1;(p/'pkg').write_bytes(bad)
            self.assertNotEqual(subprocess.run(cmd,capture_output=True).returncode,0)
            self.assertFalse((p/'out').exists())

if __name__=='__main__':unittest.main()
