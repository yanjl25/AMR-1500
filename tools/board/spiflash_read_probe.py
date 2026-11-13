"""Borrow idle SPI1 through SWD; read external Flash, restore peripheral/pins.

The core is never halted/reset. This DOES write SPI/GPIO configuration and SPI
TX data registers; it does NOT write either Flash, RAM, CAN or safety outputs.
Only 05/35/15/9F/03 Flash commands exist in this tool. No automatic write-unprotect,
reset, wake-up, erase, program or firmware download fallback.
"""

# Resolve both the grouped repository layout and flat exported tool bundles.
from pathlib import Path as _AMR_ToolPath
import sys as _AMR_tool_sys
_AMR_TOOLS_DIR = _AMR_ToolPath(__file__).resolve().parent
if (_AMR_TOOLS_DIR.parent / '_tool_entry.py').is_file():
    _AMR_TOOLS_DIR = _AMR_TOOLS_DIR.parent
if str(_AMR_TOOLS_DIR) not in _AMR_tool_sys.path:
    _AMR_tool_sys.path.insert(0, str(_AMR_TOOLS_DIR))

import argparse,hashlib,json,time
from contextlib import contextmanager
from pathlib import Path

RCC_AHB1=0x40023830
RCC_APB2=0x40023844
SPI=0x40013000
PINS=[(0x40020000,5),(0x40020400,4),(0x40020400,5),(0x40020c00,3)]
CS=0x40020c18


def rmw(t,addr,mask,value):
    t.write32(addr,(t.read32(addr)&~mask)|(value&mask))


class ReadSPI:
    def __init__(self,target,audit):self.t=target;self.audit=audit

    def wait(self,mask,want,timeout=.5):
        end=time.monotonic()+timeout
        while time.monotonic()<end:
            sr=self.t.read32(SPI+8)
            if sr&0x70:raise RuntimeError('SPI error flags: '+hex(sr))
            if sr&mask==want:return
        raise TimeoutError('SPI status wait expired')

    def byte(self,value):
        self.wait(2,2)
        self.t.write8(SPI+12,value)
        self.wait(1,1)
        return self.t.read8(SPI+12)

    def read(self,opcode,count,address=None):
        if opcode not in (0x05,0x35,0x15,0x9f,0x03):raise ValueError('Forbidden Flash command')
        if not 1<=count<=256:raise ValueError('Read length 1..256')
        if opcode==3:
            if address is None or not 0<=address<=0x1000000-count:raise ValueError('Address range')
        elif address is not None:raise ValueError('Unexpected address')
        self.audit['transactions'].append(dict(opcode=hex(opcode),address=address,length=count))
        self.t.write32(CS,1<<(3+16))
        try:
            self.byte(opcode)
            if address is not None:
                for shift in (16,8,0):self.byte((address>>shift)&255)
            data=bytes(self.byte(0xff) for _ in range(count))
            self.wait(128,0)
            return data
        finally:self.t.write32(CS,1<<3)


@contextmanager
def borrow_spi(t,audit,allow_released_boot=False):
    # Fail before any mutation if an application currently owns the peripheral.
    apb=t.read32(RCC_APB2);ahb=t.read32(RCC_AHB1)
    if apb&(1<<12):raise RuntimeError('SPI1 clock already enabled; will not share it')
    if ahb&0xb!=0xb:raise RuntimeError('Expected A/B/D GPIO clocks already on')
    saved=[]
    for port,pin in PINS:
        values={off:t.read32(port+off) for off in (0,4,8,12,20,32)}
        mode=(values[0]>>(pin*2))&3;af=(values[32]>>(pin*4))&15
        # OTA Boot disables/resets SPI1 before APP handoff, but deliberately
        # leaves AF5 and deasserted CS configured. Explicit maintenance callers
        # must verify the running readonly image/handoff before allowing this.
        boot_idle=allow_released_boot and (
            (port!=0x40020c00 and mode==2 and af==5) or
            (port==0x40020c00 and mode==1 and values[20]&(1<<pin) and not values[4]&(1<<pin)))
        if mode not in (0,3) and not (port==0x40020400 and pin==4 and mode==2 and af==0) and not boot_idle:
            raise RuntimeError('SPI pin already owned: '+hex(port)+'/'+str(pin))
        saved.append((port,pin,values))
    audit['gpio_before']=[dict(port=hex(p),pin=n,registers={hex(k):hex(v) for k,v in r.items()}) for p,n,r in saved]
    audit['configuration_restored']=False;spi_saved=None;clock_on=False
    try:
        rmw(t,RCC_APB2,1<<12,1<<12);clock_on=True
        t.read32(RCC_APB2)
        spi_saved=(t.read32(SPI),t.read32(SPI+4))
        if spi_saved[0]&64 or spi_saved[1]&3:raise RuntimeError('SPI1 unexpectedly active')
        # CS high before setting it to output, SCK low before selecting mode0.
        t.write32(CS,1<<3)
        for port,pin,_ in saved:
            rmw(t,port+4,1<<pin,0)
            rmw(t,port+8,3<<(2*pin),1<<(2*pin))
            rmw(t,port+12,3<<(2*pin),0)
            if port==0x40020c00:
                rmw(t,port,3<<(2*pin),1<<(2*pin))
            else:
                rmw(t,port+32,15<<(4*pin),5<<(4*pin))
                rmw(t,port,3<<(2*pin),2<<(2*pin))
        t.write32(SPI+4,0)
        # 8-bit mode0, master, software NSS high, APB2/256; DMA/IRQ off.
        t.write32(SPI,(1<<2)|(7<<3)|(1<<8)|(1<<9))
        t.write32(SPI,t.read32(SPI)|64)
        yield ReadSPI(t,audit)
    finally:
        if clock_on:
            t.write32(CS,1<<3)
            if spi_saved is not None:
                t.write32(SPI,t.read32(SPI)&~64)
                t.write32(SPI+4,spi_saved[1]);t.write32(SPI,spi_saved[0])
            for port,pin,values in reversed(saved):
                for off,mask in [(0,3<<(2*pin)),(4,1<<pin),(8,3<<(2*pin)),(12,3<<(2*pin)),(32,15<<(4*pin))]:
                    rmw(t,port+off,mask,values[off])
                t.write32(port+24,1<<pin if values[20]&(1<<pin) else 1<<(pin+16))
            rmw(t,RCC_APB2,1<<12,apb)
            for port,pin,values in saved:
                for off,mask in [(0,3<<(2*pin)),(4,1<<pin),(8,3<<(2*pin)),(12,3<<(2*pin)),(20,1<<pin),(32,15<<(4*pin))]:
                    if (t.read32(port+off)&mask)!=(values[off]&mask):raise RuntimeError('GPIO restore verification failed')
            if t.read32(RCC_APB2)&(1<<12):raise RuntimeError('SPI1 clock restore failed')
            audit['configuration_restored']=True


def main():
    from swd_readonly import readonly_session
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--out',type=Path,required=True);a=p.parse_args()
    if a.out.exists():p.error('Do not overwrite evidence')
    audit=dict(status='started',transactions=[],Flash_written=False,core_halted=False,core_reset=False,
               scope='SPI/GPIO temporarily configured, only external Flash read commands; partial address samples')
    try:
        with readonly_session() as s:
            with borrow_spi(s.target,audit) as spi:
                sr=spi.read(5,1)[0];audit['status_register_1']=hex(sr)
                if sr&1:raise RuntimeError('Flash BUSY; no reset or recovery commands attempted')
                ids=[spi.read(0x9f,3).hex() for _ in range(3)];audit['jedec_reads']=ids
                if len(set(ids))!=1 or ids[0]!='ef4018':raise RuntimeError('Unexpected or unstable JEDEC ID; stop without modifying protection')
                sr2=spi.read(0x35,1)[0];audit['status_register_2']=hex(sr2)
                sr3=spi.read(0x15,1)[0];audit['status_register_3']=hex(sr3)
                audit['protection_bits_W25Q128FV']=dict(BP=(sr>>2)&7,TB=(sr>>5)&1,SEC=(sr>>6)&1,
                    SRP0=(sr>>7)&1,CMP=(sr2>>6)&1,SRP1=sr2&1,QE=(sr2>>1)&1,WPS=(sr3>>2)&1)
                audit['samples']=[]
                for addr in [0,0xfff0,0x100000,0x7fff00,0xffff00]:
                    first=spi.read(3,32,addr);second=spi.read(3,32,addr)
                    if first!=second:raise RuntimeError('Read mismatch at '+hex(addr))
                    audit['samples'].append(dict(address=hex(addr),bytes=32,sha256=hashlib.sha256(first).hexdigest(),
                                                hex=first.hex(),all_ff=all(v==255 for v in first),repeat_matches=True))
                audit['status_register_1_after']=hex(spi.read(5,1)[0])
                audit['status']='JEDEC_and_partial_repeat_reads_passed_not_write_or_full_capacity_qualification'
            audit['core_still_running']=s.target.is_running()
    except Exception as exc:
        audit['status']='failed';audit['error']=str(exc);raise
    finally:
        a.out.write_text(json.dumps(audit,ensure_ascii=False,indent=2)+'\n',encoding='utf-8')
        print(json.dumps(audit,ensure_ascii=False,indent=2),flush=True)


if __name__=='__main__':main()
