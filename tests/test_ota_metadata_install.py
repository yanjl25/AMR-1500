"""No hardware: maintenance seed bounds, commit order and command failures."""
import sys,unittest,tempfile
from unittest.mock import patch
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
from ota_metadata_install import plan,program,erase_sector,expected_metadata

class SPI:
    def __init__(self):
        self.t=self;self.audit={'transactions':[]};self.frames=[];self.frame=[]
        self.memory=bytearray(b'\xff'*8192);self.wel=False;self.deny=False;self.corrupt=False
        self.ignore_erase=False
    def write32(self,a,v):
        if v==1<<19:self.frame=[]
        else:
            self.frames.append(self.frame)
            if self.frame==[6]:self.wel=not self.deny
            elif self.frame and self.frame[0]==0x20:
                assert self.wel
                address=int.from_bytes(bytes(self.frame[1:4]),'big')
                assert address in (0x700000,0x701000)
                if not self.ignore_erase:self.memory[address-0x700000:address-0x700000+4096]=b'\xff'*4096
                self.wel=False
            elif self.frame and self.frame[0]==2:
                assert self.wel
                pos=int.from_bytes(bytes(self.frame[1:4]),'big')-0x700000
                for n,b in enumerate(self.frame[4:]):self.memory[pos+n]&=b
                self.wel=False
    def byte(self,v):self.frame.append(v)
    def wait(self,*a):pass
    def read(self,op,n,address=None):
        if op==5:return bytes([2 if self.wel else 0])
        assert op==3
        data=bytes(self.memory[address-0x700000:address-0x700000+n])
        return b'\x00'*n if self.corrupt else data

class Tests(unittest.TestCase):
    def test_installed_seed_requires_verified_bundle_and_exact_size(self):
        with tempfile.TemporaryDirectory() as folder:
            p=Path(folder); rescue=p/'rescue';installed=p/'installed'
            rescue.mkdir();installed.mkdir()
            seed=b'X'*8192;(installed/'nor-metadata.bin').write_bytes(seed)
            def verified(path):return {'kind':'rescue_capture' if path==rescue else 'migration_draft'}
            with patch('ota_metadata_install.verify',side_effect=verified):
                self.assertEqual(expected_metadata(rescue,installed),seed)
                (installed/'nor-metadata.bin').write_bytes(b'X'*8191)
                with self.assertRaises(ValueError):expected_metadata(rescue,installed)
            with patch('ota_metadata_install.verify',return_value={'kind':'rescue_capture'}):
                with self.assertRaises(ValueError):expected_metadata(rescue,installed)
            with patch('ota_metadata_install.verify',side_effect=ValueError('digest mismatch')):
                with self.assertRaises(ValueError):expected_metadata(rescue,installed)

    def test_bounds_no_transactions(self):
        for a,b in [(0x6fffff,b'x'),(0x702000,b'x'),(0x7000ff,b'xx'),(0x700000,b'')]:
            s=SPI()
            with self.assertRaises(ValueError):program(s,a,b)
            self.assertFalse(s.frames)
    def test_blank_and_padding_required(self):
        for seed,old in [(b'x',b'\xff'*8192),(b'\xff'*8192,b'\x00'*8192),(b'\x00'*8192,b'\xff'*8192)]:
            with self.assertRaises(ValueError):plan(seed,old)
    def test_body_then_commit_two_sectors(self):
        seed=bytearray(b'\xff'*8192)
        for n in (0,4096):seed[n:n+128]=b'B'*124+b'CMIT'
        s=SPI()
        for address,body,commit in plan(seed,b'\xff'*8192):
            program(s,address,body);program(s,address+124,commit)
        self.assertEqual(s.memory,seed)
        self.assertEqual([f[0] for f in s.frames],[6,2]*4)
        self.assertEqual([t['length'] for t in s.audit['transactions']],[124,4,124,4])
    def test_failed_wel_and_bad_readback_rejected(self):
        s=SPI();s.deny=True
        with self.assertRaises(RuntimeError):program(s,0x700000,b'x')
        self.assertEqual(s.frames,[[6]])
        s=SPI();s.corrupt=True
        with self.assertRaises(RuntimeError):program(s,0x700000,b'x')

    def test_explicit_replacement_is_bounded_and_commits_last(self):
        seed=bytearray(b'\xff'*8192)
        for n in (0,4096):seed[n:n+128]=b'B'*124+b'CMIT'
        old=b'\0'*8192
        with self.assertRaises(ValueError):plan(seed,old)
        s=SPI();s.memory[:]=old
        for address,body,commit in plan(seed,old,True):
            erase_sector(s,address);program(s,address,body);program(s,address+124,commit)
        self.assertEqual(s.memory,seed)
        self.assertEqual([f[0] for f in s.frames],[6,32,6,2,6,2]*2)
        for address in (0x6ff000,0x700001,0x702000,0x800000):
            bad=SPI()
            with self.assertRaises(ValueError):erase_sector(bad,address)
            self.assertFalse(bad.frames)

    def test_erase_failure_does_not_program(self):
        s=SPI();s.deny=True
        with self.assertRaises(RuntimeError):erase_sector(s,0x700000)
        self.assertEqual(s.frames,[[6]])
        s=SPI();s.memory[:]=b'\0'*8192;s.ignore_erase=True
        with self.assertRaises(RuntimeError):erase_sector(s,0x700000)
        self.assertNotIn(2,[f[0] for f in s.frames])

if __name__=='__main__':unittest.main()
