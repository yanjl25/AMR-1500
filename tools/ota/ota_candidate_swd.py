"""Explicit SWD maintenance candidate writer, not the PC/RK OTA service.

Only accepts the verified permanent-readonly baseline as candidate. Writes the
candidate slot and the inactive journal sector; never rollback or internal Flash.
Does not reset or start installation. Production C core plans journal updates.
"""

# Resolve both the grouped repository layout and flat exported tool bundles.
from pathlib import Path as _AMR_ToolPath
import sys as _AMR_tool_sys
_AMR_TOOLS_DIR = _AMR_ToolPath(__file__).resolve().parent
if (_AMR_TOOLS_DIR.parent / '_tool_entry.py').is_file():
    _AMR_TOOLS_DIR = _AMR_TOOLS_DIR.parent
if str(_AMR_TOOLS_DIR) not in _AMR_tool_sys.path:
    _AMR_tool_sys.path.insert(0, str(_AMR_TOOLS_DIR))

import argparse,json,hashlib,subprocess,time,zlib
from pathlib import Path
from ota_package import inspect as inspect_package
from ota_migration import verify
from spiflash_read_probe import SPI,CS,ReadSPI,borrow_spi
from spiflash_backup import RegisterSPI,configured_session,identity

CANDIDATE=0x702000

def bounds(address,length,erase=False):
    if length<=0 or not (0x700000<=address<address+length<=0x702000 or
                        CANDIDATE<=address<address+length<=0x800000):
        raise ValueError('Outside metadata/candidate; rollback is forbidden')
    if erase and (length!=4096 or address%4096):raise ValueError('Sector bounds')

class Writer(RegisterSPI):
    def mode8(self):
        self.wait(128,0);v=self.t.read32(SPI)
        self.t.write32(SPI,v&~64);self.t.write32(SPI,(v&~(64|2048))|64)
    def read(self,opcode,count,address=None):
        self.mode8();return ReadSPI.read(self,opcode,count,address)
    def raw_command(self,opcode,address=None):
        if opcode not in (6,0x20):raise ValueError('Forbidden command')
        if opcode==0x20:bounds(address,4096,True)
        self.mode8();self.t.write32(CS,1<<19)
        try:
            self.byte(opcode)
            if address is not None:
                for shift in (16,8,0):self.byte((address>>shift)&255)
            self.wait(128,0)
        finally:self.t.write32(CS,1<<3)
    def ready(self):
        if self.read(5,1)[0]&0xfd or self.read(0x35,1)[0]&0x41 or self.read(0x15,1)[0]&4:
            raise RuntimeError('Busy/protected; no unprotect')
    def enable(self):
        self.ready();self.raw_command(6)
        if self.read(5,1)[0]&3!=2:raise RuntimeError('WEL missing')
    def done(self):
        end=time.monotonic()+3
        while self.read(5,1)[0]&1:
            if time.monotonic()>end:raise TimeoutError('NOR busy deadline')
    def read_all(self,address,length):
        if length%2:raise ValueError('Read even length')
        self.mode16()
        return b''.join(super(Writer,self).read_data(address+n,min(65536,length-n))
                        for n in range(0,length,65536))
    def erase(self,address):
        bounds(address,4096,True);self.enable();self.raw_command(0x20,address);self.done()
        if self.read_all(address,4096)!=b'\xff'*4096:raise RuntimeError('Erase readback')
        self.audit['transactions'].append(dict(opcode='0x20',address=address))
    def page(self,address,data):
        bounds(address,len(data))
        if not data or len(data)>256 or len(data)%2 or address//256!=(address+len(data)-1)//256:
            raise ValueError('Even page bounds')
        self.enable();self.mode16();self.t.write32(CS,1<<19)
        ap=self.t.selected_core.ap;offset=ap._reg_offset;saved=None
        try:
            self.word(0x0200|(address>>16));self.word(address&65535)
            # Same fixed-DR transport as the qualified reader. Drain each RX
            # word; no AP address increment and no application RAM borrowing.
            saved=ap.read_reg(offset);ap.write_reg(offset,saved&~0x30);ap.write_reg(offset+4,SPI+12)
            pending=[]
            for n in range(0,len(data),2):
                ap.write_reg(offset+12,int.from_bytes(data[n:n+2],'big'))
                pending.append(ap.read_reg(offset+12,now=False))
            for value in pending:value()
        finally:
            if saved is not None:ap.write_reg(offset,saved)
            try:self.wait(128,0)
            finally:self.t.write32(CS,1<<3)
        if self.t.read16(SPI+8)&0x71:raise RuntimeError('SPI program overrun')
        self.done()
        if self.read_all(address,len(data))!=data:raise RuntimeError('Page readback mismatch')
        self.audit['transactions'].append(dict(opcode='0x02',address=address,length=len(data)))

def metadata(core,path):
    r=subprocess.run([str(core),'--metadata-json',str(path)],capture_output=True,check=True)
    return json.loads(r.stdout)

def main():
    p=argparse.ArgumentParser(description=__doc__)
    for name in ['draft','rescue','package','core','out-dir']:p.add_argument('--'+name,type=Path,required=True)
    p.add_argument('--uid',required=True);p.add_argument('--stage',action='store_true',required=True)
    p.add_argument('--installed-draft',type=Path)
    a=p.parse_args()
    if verify(a.draft)['kind']!='migration_draft' or verify(a.rescue)['kind']!='rescue_capture':raise ValueError('Wrong bundles')
    data=a.package.read_bytes();info=inspect_package(data)
    image=(a.draft/'baseline/amr_firmware.bin').read_bytes()
    if data[64:]!=image:raise ValueError('Only exact verified permanent-readonly baseline allowed')
    installed=a.installed_draft or a.draft
    if verify(installed)['kind']!='migration_draft':raise ValueError('Wrong installed draft')
    active_image=(installed/'baseline/amr_firmware.bin').read_bytes()
    a.out_dir.mkdir(parents=True,exist_ok=False)
    padded=data+b'\xff'*(len(data)%2);audit=dict(status='started',transactions=[],scope='maintenance SWD; candidate+inactive journal only',package=info)
    try:
        with configured_session(8000000) as session:
            t=session.target
            if bytes(t.read_memory_block8(0x1fff7a10,12)).hex()!=a.uid:raise RuntimeError('Wrong MCU')
            if not t.read32(0x40021810)&128:raise RuntimeError('ESTOP input not asserted')
            handoff=bytes(t.read_memory_block8(0x2001ff80,64))
            if handoff[:4]!=b'HOF2' or zlib.crc32(handoff[:60])!=int.from_bytes(handoff[60:64],'little'):
                raise RuntimeError('Invalid running Boot handoff')
            actual=b''.join(bytes(t.read_memory_block8(0x08010000+n,min(16384,len(active_image)-n))) for n in range(0,len(active_image),16384))
            if actual!=active_image:raise RuntimeError('Installed application is not verified readonly baseline')
            with borrow_spi(t,audit,allow_released_boot=True):
                w=Writer(t,audit);audit['identity']=identity(w)
                before=w.read_all(0x700000,8192);(a.out_dir/'metadata-before.bin').write_bytes(before)
                current=metadata(a.core,a.out_dir/'metadata-before.bin')
                if current['state']!=1 or current['active_size']!=len(active_image) or current['active_crc']!=zlib.crc32(active_image):raise RuntimeError('Active mismatch/not confirmed')
                subprocess.run([str(a.core),'--plan-stage',str(a.out_dir/'metadata-before.bin'),str(a.package),str(a.out_dir/'metadata-planned.bin')],check=True)
                planned=(a.out_dir/'metadata-planned.bin').read_bytes();next_state=metadata(a.core,a.out_dir/'metadata-planned.bin')
                slot=1-current['slot'];base=slot*4096
                if next_state['state']!=2 or next_state['slot']!=slot or planned[(1-slot)*4096:(2-slot)*4096]!=before[(1-slot)*4096:(2-slot)*4096]:raise RuntimeError('Unsafe journal plan')
                previous=w.read_all(CANDIDATE,len(padded));(a.out_dir/'candidate-before.bin').write_bytes(previous)
                for n in range(0,len(padded),4096):
                    if previous[n:n+4096]!=b'\xff'*len(previous[n:n+4096]):w.erase(CANDIDATE+n)
                for n in range(0,len(padded),256):
                    page=padded[n:n+256]
                    if page!=b'\xff'*len(page):w.page(CANDIDATE+n,page)
                    if n%32768==0:print(json.dumps(dict(candidate_bytes=n,total=len(padded))),flush=True)
                received=w.read_all(CANDIDATE,len(padded));(a.out_dir/'candidate-readback.bin').write_bytes(received[:len(data)])
                if received!=padded:raise RuntimeError('Whole candidate differs')
                subprocess.run([str(a.core),'--check-package',str(a.out_dir/'candidate-readback.bin')],check=True)
                if w.read_all(0x700000,8192)!=before:raise RuntimeError('Journal changed during candidate write')
                if bytes(t.read_memory_block8(0x2001ff80,64))!=handoff:
                    raise RuntimeError('Application reset during transfer; refuse stage')
                w.erase(0x700000+base);w.page(0x700000+base,planned[base:base+124]);w.page(0x700000+base+124,planned[base+124:base+128])
                after=w.read_all(0x700000,8192);(a.out_dir/'metadata-after.bin').write_bytes(after)
                if after!=planned:raise RuntimeError('Committed journal differs')
                audit.update(metadata_before=current,metadata_after=metadata(a.core,a.out_dir/'metadata-after.bin'),candidate_sha256=hashlib.sha256(received[:len(data)]).hexdigest())
            if not t.is_running():raise RuntimeError('Core stopped unexpectedly')
        audit['status']='PASS_STAGED_NOT_RESET'
    except BaseException as exc:audit.update(status='FAILED',error=str(exc));raise
    finally:(a.out_dir/'result.json').write_text(json.dumps(audit,indent=2)+'\n',encoding='utf-8')

if __name__=='__main__':main()
