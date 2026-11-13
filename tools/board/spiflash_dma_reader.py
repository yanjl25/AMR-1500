"""Optional SPI1 DMA2 reader using clock-disabled, saved/restored backup SRAM.

No program code or RAM belonging to the running application is overwritten.
The complete 4KiB backup SRAM is saved to disk BEFORE dummy/buffer writes and
restored bytewise afterwards. Refuses active DMA2/BKPSRAM and any enabled stream.
"""

# Resolve both the grouped repository layout and flat exported tool bundles.
from pathlib import Path as _AMR_ToolPath
import sys as _AMR_tool_sys
_AMR_TOOLS_DIR = _AMR_ToolPath(__file__).resolve().parent
if (_AMR_TOOLS_DIR.parent / '_tool_entry.py').is_file():
    _AMR_TOOLS_DIR = _AMR_TOOLS_DIR.parent
if str(_AMR_TOOLS_DIR) not in _AMR_tool_sys.path:
    _AMR_tool_sys.path.insert(0, str(_AMR_TOOLS_DIR))

from contextlib import contextmanager
from pathlib import Path
import hashlib,time
from spiflash_read_probe import SPI,CS,RCC_AHB1,rmw

DMA=0x40026400
RX=DMA+0x10
TX=DMA+0x58
BKP=0x40024000
PWR=0x40007000
APB1=0x40023840
FLAGS=0x3d|(0x3d<<22)
ERRORS=0x0d|(0x0d<<22)


@contextmanager
def scratch(t,audit):
    ahb=t.read32(RCC_AHB1);apb=t.read32(APB1)
    if ahb&((1<<22)|(1<<18)):raise RuntimeError('DMA2 or backup SRAM clock already in use')
    backup=None;saved=None;pwr=None;enabled=False
    audit['backup_SRAM_restored']=False
    try:
        rmw(t,APB1,1<<28,1<<28);pwr=t.read32(PWR)
        rmw(t,RCC_AHB1,(1<<22)|(1<<18),(1<<22)|(1<<18));enabled=True
        t.read32(RCC_AHB1)
        if any(t.read32(DMA+0x10+i*0x18)&1 for i in range(8)):
            raise RuntimeError('DMA stream enabled; do not borrow suspended application DMA')
        if t.read32(DMA)&FLAGS:raise RuntimeError('Existing DMA flags; do not overwrite history')
        saved={base:[t.read32(base+off) for off in range(0,24,4)] for base in [RX,TX]}
        backup=bytes(t.read_memory_block8(BKP,4096))
        path=Path(audit['scratch_backup_file']);path.write_bytes(backup)
        audit['backup_SRAM_sha256_before']=hashlib.sha256(backup).hexdigest()
        rmw(t,PWR,1<<8,1<<8)
        if not t.read32(PWR)&(1<<8):raise RuntimeError('Backup-domain write access not enabled')
        t.write16(BKP+4094,65535)
        if t.read16(BKP+4094)!=65535:raise RuntimeError('Backup SRAM dummy write/read failed')
        audit['temporary_backup_SRAM_writes']=True
        yield
    finally:
        if enabled:
            t.write32(SPI+4,0)
            if saved is not None:
                for base in [RX,TX]:
                    t.write32(base,t.read32(base)&~1)
                    end=time.monotonic()+.5
                    while t.read32(base)&1:
                        if time.monotonic()>end:raise RuntimeError('DMA would not stop; buffer not restored while active')
                t.write32(DMA+8,FLAGS)
                for base,values in saved.items():
                    for off,value in zip(range(0,24,4),values):t.write32(base+off,value)
            if backup is not None:
                rmw(t,PWR,1<<8,1<<8);t.read32(PWR)
                t.write_memory_block8(BKP,backup)
                if bytes(t.read_memory_block8(BKP,4096))!=backup:
                    raise RuntimeError('Backup SRAM restoration differs; host original preserved')
                audit['backup_SRAM_restored']=True
            if pwr is not None:rmw(t,PWR,1<<8,pwr)
            rmw(t,RCC_AHB1,(1<<22)|(1<<18),ahb)
        rmw(t,APB1,1<<28,apb)
        if (t.read32(RCC_AHB1)&((1<<22)|(1<<18)))!=(ahb&((1<<22)|(1<<18))):
            raise RuntimeError('DMA2/backup SRAM clock restoration failed')
        if (t.read32(APB1)&(1<<28))!=(apb&(1<<28)):
            raise RuntimeError('PWR clock restoration failed')
        audit['borrowed_clocks_restored']=True


def dma_chunk(reader,address,length):
    if not 0<length<=4080 or length%2:raise ValueError('DMA buffer bounds')
    t=reader.t
    reader.audit['transactions'].append(dict(opcode='0x03',address=address,length=length,transport='DMA2->saved backup SRAM'))
    t.write32(DMA+8,FLAGS)
    for base in [RX,TX]:
        if t.read32(base)&1:raise RuntimeError('DMA unexpectedly active before read')
        t.write32(base+4,length//2);t.write32(base+8,SPI+12)
        t.write32(base+12,BKP if base==RX else BKP+4094)
        t.write32(base+16,0);t.write32(base+20,0)
    t.write32(RX,(3<<25)|(1<<11)|(1<<13)|(1<<10))
    t.write32(TX,(3<<25)|(1<<11)|(1<<13)|(1<<6))
    t.write32(CS,1<<(3+16))
    try:
        reader.word(0x0300|(address>>16));reader.word(address&65535)
        t.write32(RX,t.read32(RX)|1);t.write32(TX,t.read32(TX)|1)
        t.write32(SPI+4,3)
        end=time.monotonic()+.5
        while True:
            flags=t.read32(DMA)
            if flags&ERRORS:raise RuntimeError('DMA error '+hex(flags))
            if flags&(0x20|(0x20<<22))==(0x20|(0x20<<22)):break
            if time.monotonic()>end:raise TimeoutError('DMA read timeout')
        t.write32(SPI+4,0);reader.wait(128,0)
        if t.read32(RX+4) or t.read32(TX+4) or t.read16(SPI+8)&0x71:
            raise RuntimeError('Incomplete DMA / SPI overrun')
        raw=bytes(t.read_memory_block8(BKP,length));data=bytearray(length)
        data[0::2]=raw[1::2];data[1::2]=raw[0::2]
        return bytes(data)
    finally:
        t.write32(SPI+4,0)
        for base in [RX,TX]:t.write32(base,t.read32(base)&~1)
        t.write32(CS,1<<3)


def reader_type(base_class):
    class DMAReader(base_class):
        def resources(self):return scratch(self.t,self.audit)
        def read_data(self,address,length):
            if length<=0 or length>65536 or length%2 or address<0 or address+length>16*1024*1024:
                raise ValueError('Read bounds/even length')
            data=bytearray()
            for start in range(0,length,4080):data.extend(dma_chunk(self,address+start,min(4080,length-start)))
            return bytes(data)
    return DMAReader
