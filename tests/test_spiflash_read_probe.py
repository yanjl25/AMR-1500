"""Host checks for Flash read-only commands and peripheral restoration."""
import sys,unittest
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
from spiflash_read_probe import ReadSPI,borrow_spi,RCC_AHB1,RCC_APB2,PINS


class Registers:
    def __init__(self):self.mem={RCC_AHB1:0xb,RCC_APB2:0x4000};self.writes=[]
    def read32(self,a):return self.mem.get(a,0)
    def write32(self,a,v):
        self.writes.append((a,v));self.mem[a]=v
        for base in {p for p,_ in PINS}:
            if a==base+24:
                self.mem[base+20]=(self.mem.get(base+20,0)|(v&65535))&~(v>>16)


class ProbeTests(unittest.TestCase):
    def boot_pins(self):
        t=Registers()
        for port,pin in PINS:
            t.mem[port]=t.read32(port)|((1 if port==0x40020c00 else 2)<<(pin*2))
            if port!=0x40020c00:t.mem[port+32]=t.read32(port+32)|(5<<(pin*4))
            else:t.mem[port+20]=1<<pin
        return t

    def test_released_boot_requires_opt_in_and_restores(self):
        t=self.boot_pins();original=dict(t.mem)
        with self.assertRaises(RuntimeError):
            with borrow_spi(t,{}):pass
        self.assertEqual(t.writes,[])
        audit={}
        with borrow_spi(t,audit,allow_released_boot=True):pass
        self.assertTrue(audit['configuration_restored'])
        for a,v in original.items():self.assertEqual(t.read32(a),v)

    def test_boot_opt_in_still_refuses_clock_other_af_or_selected_cs(self):
        for fault in ['clock','af','cs']:
            t=self.boot_pins()
            if fault=='clock':t.mem[RCC_APB2]|=1<<12
            if fault=='af':t.mem[0x40020020]=4<<20
            if fault=='cs':t.mem[0x40020c14]=0
            with self.assertRaises(RuntimeError):
                with borrow_spi(t,{},allow_released_boot=True):pass
            self.assertEqual(t.writes,[])
    def test_forbidden_commands_do_not_touch_hardware(self):
        t=Registers();spi=ReadSPI(t,dict(transactions=[]))
        for opcode in [1,2,6,0x20,0x60,0xc7,0x66,0x99,0xab]:
            with self.assertRaises(ValueError):spi.read(opcode,1)
        self.assertEqual(t.writes,[])

    def test_active_SPI_refused_before_mutation(self):
        t=Registers();t.mem[RCC_APB2]|=1<<12
        with self.assertRaises(RuntimeError):
            with borrow_spi(t,{}):pass
        self.assertEqual(t.writes,[])

    def test_restore_even_on_read_failure_preserves_other_pins(self):
        t=Registers();audit={};base=PINS[0][0]
        with self.assertRaisesRegex(RuntimeError,'simulated'):
            with borrow_spi(t,audit):
                t.mem[base]|=1<<18  # other application pin changes during read
                t.mem[base+20]=t.read32(base+20)|(1<<9)
                raise RuntimeError('simulated')
        self.assertTrue(audit['configuration_restored'])
        self.assertEqual(t.mem[RCC_APB2],0x4000)
        self.assertEqual(t.read32(base)&(3<<10),0)
        self.assertTrue(t.read32(base)&(1<<18))
        self.assertTrue(t.read32(base+20)&(1<<9))

    def test_owned_pin_refused_before_mutation(self):
        t=Registers();t.mem[PINS[0][0]]=1<<10
        with self.assertRaises(RuntimeError):
            with borrow_spi(t,{}):pass
        self.assertEqual(t.writes,[])


if __name__=='__main__':unittest.main()
