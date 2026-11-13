"""Read-only 16MiB backup through idle SPI1 and deferred SWD transfers.

No core halt/reset, application RAM/firmware writes, Flash writes or protection changes.
Optional DMA transport borrows saved/restored backup SRAM, not application RAM.
Borrows/restores the same pins as spiflash_read_probe. 16-bit SPI mode0 /4.
"""

# Resolve both the grouped repository layout and flat exported tool bundles.
from pathlib import Path as _AMR_ToolPath
import sys as _AMR_tool_sys
_AMR_TOOLS_DIR = _AMR_ToolPath(__file__).resolve().parent
if (_AMR_TOOLS_DIR.parent / '_tool_entry.py').is_file():
    _AMR_TOOLS_DIR = _AMR_TOOLS_DIR.parent
if str(_AMR_TOOLS_DIR) not in _AMR_tool_sys.path:
    _AMR_tool_sys.path.insert(0, str(_AMR_TOOLS_DIR))

import argparse,hashlib,json,os,time
from contextlib import contextmanager,nullcontext
from pathlib import Path
from types import SimpleNamespace
from spiflash_read_probe import borrow_spi,ReadSPI,SPI,CS

SIZE=16*1024*1024


class GuardTarget:
    """Fall back to the original debug clock before exception cleanup writes."""
    def __init__(self,target,probe,previous):self.target=target;self.probe=probe;self.previous=previous
    def recover_clock(self):self.probe.set_clock(self.previous)
    def __getattr__(self,name):
        value=getattr(self.target,name)
        if not callable(value):return value
        def call(*args,**kwargs):
            try:return value(*args,**kwargs)
            except BaseException:self.recover_clock();raise
        return call


@contextmanager
def configured_session(frequency):
    from swd_readonly import readonly_session
    with readonly_session() as s:
        previous=s.options.get('frequency')
        low=bytes(s.target.read_memory_block8(0x08000000,256))
        try:
            s.probe.set_clock(frequency)
            if bytes(s.target.read_memory_block8(0x08000000,256))!=low:
                raise RuntimeError('Debug-clock qualification mismatch before GPIO changes')
            yield SimpleNamespace(target=GuardTarget(s.target,s.probe,previous))
        finally:s.probe.set_clock(previous)


class BatchSPI(ReadSPI):
    def mode16(self):
        self.wait(128,0)
        self.t.write32(SPI,self.t.read32(SPI)&~64)
        self.t.write32(SPI,(1<<2)|(1<<3)|(1<<8)|(1<<9)|(1<<11)|64)

    def word(self,v):
        self.wait(2,2);self.t.write16(SPI+12,v);self.wait(1,1)
        return self.t.read16(SPI+12)

    def read_data(self,address,length):
        if length<=0 or length>65536 or length%2 or address<0 or address+length>SIZE:
            raise ValueError('Read bounds/even length')
        self.audit['transactions'].append(dict(opcode='0x03',address=address,length=length))
        self.t.write32(CS,1<<(3+16));data=bytearray()
        try:
            self.word(0x0300|(address>>16));self.word(address&65535)
            for start in range(0,length,64):
                pending=[]
                for _ in range(min(64,length-start)//2):
                    self.t.write16(SPI+12,65535)
                    status=self.t.read16(SPI+8,now=False)
                    value=self.t.read16(SPI+12,now=False)
                    pending.append((status,value))
                for status,value in pending:
                    sr=status();v=value()
                    if sr&0x70 or not sr&1:
                        raise RuntimeError('Batched SPI transfer not ready/error: '+hex(sr))
                    data.extend(v.to_bytes(2,'big'))
            self.wait(128,0)
            return bytes(data)
        except BaseException:
            if hasattr(self.t,'recover_clock'):self.t.recover_clock()
            raise
        finally:self.t.write32(CS,1<<3)


class RegisterSPI(BatchSPI):
    """Keep MEM-AP TAR on SPI DR, address increment disabled, to reduce USB work.

    Read03 payload uses AP reads/writes at one address only. SPI /4 completes a
    16-bit word well before SWD delivery. End-of-batch RXNE/OVR are checked;
    slow-reader and duplicate-block comparison are mandatory before backup.
    """
    def read_data(self,address,length):
        if length<=0 or length>65536 or length%2 or address<0 or address+length>SIZE:
            raise ValueError('Read bounds/even length')
        ap=self.t.selected_core.ap;offset=ap._reg_offset
        self.audit['transactions'].append(dict(opcode='0x03',address=address,length=length,transport='MEM-AP fixed DR'))
        self.t.write32(CS,1<<(3+16));data=bytearray()
        try:
            self.word(0x0300|(address>>16));self.word(address&65535)
            for start in range(0,length,512):
                saved_csw=ap.read_reg(offset)
                try:
                    ap.write_reg(offset,saved_csw&~0x30) # retain halfword size; no increment
                    ap.write_reg(offset+4,SPI+12)
                    pending=[]
                    for _ in range(min(512,length-start)//2):
                        ap.write_reg(offset+12,65535)
                        pending.append(ap.read_reg(offset+12,now=False))
                    for value in pending:data.extend((value()&65535).to_bytes(2,'big'))
                finally:ap.write_reg(offset,saved_csw)
                self.wait(128,0)
                if self.t.read16(SPI+8)&0x71:raise RuntimeError('SPI overrun/error/unconsumed data in batch')
            return bytes(data)
        except BaseException:
            if hasattr(self.t,'recover_clock'):self.t.recover_clock()
            raise
        finally:self.t.write32(CS,1<<3)


def identity(spi):
    status=spi.read(5,1)[0]
    if status&1:raise RuntimeError('Flash busy; no recovery/reset attempted')
    ids=[spi.read(0x9f,3).hex() for _ in range(3)]
    if ids!=['ef4018']*3:raise RuntimeError('Unexpected/unstable Flash identity')
    return dict(jedec=ids,status=[status,spi.read(0x35,1)[0],spi.read(0x15,1)[0]])


def benchmark(session,audit,transport=BatchSPI):
    with borrow_spi(session.target,audit) as slow:
        audit['identity']=identity(slow)
        references={addr:slow.read(3,256,addr) for addr in [0,0x2000,0xff00,0x7fff00,0xffff00]}
        fast=transport(session.target,audit);fast.mode16()
        with fast.resources() if hasattr(fast,'resources') else nullcontext():
            for addr,expected in references.items():
                if fast.read_data(addr,256)!=expected:raise RuntimeError('Fast/slow mismatch at '+hex(addr))
            started=time.monotonic();first=fast.read_data(0,65536);elapsed=time.monotonic()-started
            second=fast.read_data(0,65536)
        if first!=second:raise RuntimeError('64KiB repeated batch read mismatch')
        audit.update(benchmark_bytes=65536,elapsed_s=elapsed,bytes_per_s=65536/elapsed,
                     estimated_two_pass_seconds=SIZE*2/(65536/elapsed),
                     first64KiB_sha256=hashlib.sha256(first).hexdigest(),fast_slow_comparison=True,
                     repeated_64KiB_match=True)


def backup_pass(session,audit,path,transport=BatchSPI):
    started=time.monotonic();digest=hashlib.sha256();last_report=started
    with borrow_spi(session.target,audit) as slow:
        audit['identity']=identity(slow)
        fast=transport(session.target,audit);fast.mode16()
        with (fast.resources() if hasattr(fast,'resources') else nullcontext()),path.open('xb') as f:
            for address in range(0,SIZE,65536):
                data=fast.read_data(address,65536)
                if len(data)!=65536:raise RuntimeError('Short chunk')
                f.write(data);digest.update(data)
                now=time.monotonic()
                if now-last_report>=20:
                    f.flush();os.fsync(f.fileno())
                    print(json.dumps(dict(file=path.name,bytes=address+len(data),total=SIZE,
                        elapsed_s=round(now-started,1),bytes_per_s=round((address+len(data))/(now-started)))),flush=True)
                    last_report=now
            f.flush();os.fsync(f.fileno())
        audit.update(bytes=path.stat().st_size,sha256=digest.hexdigest(),elapsed_s=time.monotonic()-started)
        if audit['bytes']!=SIZE:raise RuntimeError('Wrong image size')
    audit['core_still_running']=session.target.is_running()


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--out-dir',type=Path,required=True)
    p.add_argument('--backup',action='store_true',help='Without this, benchmark only')
    p.add_argument('--fixed-register',action='store_true',help='Use fixed-address MEM-AP SPI data transfers')
    p.add_argument('--backup-sram-dma',action='store_true',help='Borrow clock-disabled DMA2 and preserved 4KiB backup SRAM')
    p.add_argument('--swd-frequency',type=int,choices=[1000000,4000000,8000000],default=1000000)
    a=p.parse_args();a.out_dir.mkdir(parents=True,exist_ok=False)
    report=dict(status='started',capacity=SIZE,scope='external Flash read commands only; temporary SPI/GPIO config',
                core_halted=False,core_reset=False,Flash_written=False,passes=[])
    report['tool_sha256']=hashlib.sha256(Path(__file__).read_bytes()).hexdigest()
    def save():
        temp=a.out_dir/'manifest.tmp.json';temp.write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n',encoding='utf-8');temp.replace(a.out_dir/'manifest.json')
    try:
        test=dict(transactions=[]);report['benchmark']=test
        transport=RegisterSPI if a.fixed_register else BatchSPI
        if a.backup_sram_dma:
            from spiflash_dma_reader import reader_type
            transport=reader_type(BatchSPI)
            test['scratch_backup_file']=str(a.out_dir/'benchmark-backup-sram-before.bin')
        report['temporary_backup_SRAM_writes']=a.backup_sram_dma
        report['transport']=transport.__name__
        report['requested_swd_frequency']=a.swd_frequency
        with configured_session(a.swd_frequency) as session:benchmark(session,test,transport)
        print(json.dumps(test,ensure_ascii=False),flush=True);save()
        if not a.backup:report['status']='benchmark_passed_no_full_backup';return
        for number in (1,2):
            entry=dict(number=number,transactions=[]);report['passes'].append(entry)
            if a.backup_sram_dma:entry['scratch_backup_file']=str(a.out_dir/('pass-'+str(number)+'-backup-sram-before.bin'))
            part=a.out_dir/('pass-'+str(number)+'.partial.bin')
            with configured_session(a.swd_frequency) as session:backup_pass(session,entry,part,transport)
            final=part.with_name('pass-'+str(number)+'.bin');part.rename(final);entry['file']=final.name;save()
        first=a.out_dir/'pass-1.bin';second=a.out_dir/'pass-2.bin'
        same=True
        with first.open('rb') as f,second.open('rb') as g:
            while True:
                left=f.read(65536);right=g.read(65536)
                if left!=right:same=False;break
                if not left:break
        report['bytewise_identical']=same
        if not same:raise RuntimeError('Two full reads differ; preserve both, do not designate backup valid')
        if report['passes'][0]['identity']!=report['passes'][1]['identity']:raise RuntimeError('Identity/status changed between reads')
        report['status']='two_full_reads_bytewise_and_SHA256_verified'
        print(json.dumps(dict(status=report['status'],bytes=SIZE,sha256=report['passes'][0]['sha256'])),flush=True)
    except BaseException as exc:
        report['status']='failed_or_interrupted';report['error']=str(exc);raise
    finally:save()


if __name__=='__main__':main()
