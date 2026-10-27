"""Failure-path checks. No USB access or real hardware."""
import json,sys,tempfile,unittest
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
from spiflash_dma_reader import scratch,DMA,BKP,RCC_AHB1,APB1,PWR
from spiflash_backup import GuardTarget
from analyze_spiflash_backup import analyze


class Fake:
    def __init__(self):
        self.reg={RCC_AHB1:0xb};self.data=bytearray((i*13)%256 for i in range(4096));self.writes=[]
    def read32(self,a):return self.reg.get(a,0)
    def write32(self,a,v):self.reg[a]=v;self.writes.append((a,v))
    def read16(self,a):return int.from_bytes(self.data[a-BKP:a-BKP+2],'little')
    def write16(self,a,v):self.data[a-BKP:a-BKP+2]=v.to_bytes(2,'little')
    def read_memory_block8(self,a,n):
        if a!=BKP or n!=4096:raise AssertionError('Outside scratch')
        return self.data
    def write_memory_block8(self,a,data):
        if a!=BKP or len(data)!=4096:raise AssertionError('Outside scratch')
        self.data[:]=data


class BackupTests(unittest.TestCase):
    def test_refuse_active_DMA_before_any_mutation(self):
        t=Fake();t.reg[RCC_AHB1]|=1<<22
        with self.assertRaises(RuntimeError):
            with scratch(t,{}):pass
        self.assertEqual(t.writes,[])

    def test_refuse_enabled_backup_SRAM_before_any_mutation(self):
        t=Fake();t.reg[RCC_AHB1]|=1<<18
        with self.assertRaises(RuntimeError):
            with scratch(t,{}):pass
        self.assertEqual(t.writes,[])

    def test_preserve_suspended_application_stream(self):
        t=Fake();t.reg[DMA+0x28]=1
        with self.assertRaises(RuntimeError):
            with scratch(t,{}):pass
        self.assertEqual(t.reg[DMA+0x28],1)
        self.assertEqual(t.reg[RCC_AHB1],0xb)

    def test_exception_restores_original_buffer_and_clocks(self):
        t=Fake();original=bytes(t.data)
        with tempfile.TemporaryDirectory(dir=Path(__file__).resolve().parents[1]/'build') as root:
            audit=dict(scratch_backup_file=str(Path(root)/'original.bin'))
            with self.assertRaisesRegex(RuntimeError,'transfer failed'):
                with scratch(t,audit):
                    self.assertEqual(Path(audit['scratch_backup_file']).read_bytes(),original)
                    t.data[:]=bytes(4096)
                    raise RuntimeError('transfer failed')
            self.assertEqual(bytes(t.data),original)
            self.assertEqual(t.read32(RCC_AHB1),0xb)
            self.assertEqual(t.read32(APB1)&(1<<28),0)
            self.assertEqual(t.read32(PWR)&(1<<8),0)
            self.assertTrue(audit['backup_SRAM_restored'])
            self.assertTrue(audit['borrowed_clocks_restored'])

    def test_failed_access_restores_debug_clock(self):
        class Target:
            def read32(self,*args):raise RuntimeError('debug failure')
        class Probe:
            frequency=None
            def set_clock(self,n):self.frequency=n
        probe=Probe();guard=GuardTarget(Target(),probe,1000000)
        with self.assertRaises(RuntimeError):guard.read32(0)
        self.assertEqual(probe.frequency,1000000)

    def test_unverified_image_cannot_be_reported_complete(self):
        with tempfile.TemporaryDirectory(dir=Path(__file__).resolve().parents[1]/'build') as root:
            p=Path(root);(p/'manifest.json').write_text(json.dumps(dict(status='failed_or_interrupted')))
            with self.assertRaises(ValueError):analyze(p,p)


if __name__=='__main__':unittest.main()
