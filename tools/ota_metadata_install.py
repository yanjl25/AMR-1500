"""Maintenance-only: seed OTA journals, or explicitly replace from fresh rescue.

Default refuses nonblank metadata. Explicit --replace-from-rescue permits only
two fixed 4KiB OTA journal sectors. Never unprotect/reset/program internal Flash.
Requires verified rescue and draft; entire old 8KiB must match rescue, or an
explicit verified installed draft after a prior completed migration.
"""
import argparse
import hashlib
import json
import time
from pathlib import Path
from ota_migration import verify
from spiflash_read_probe import ReadSPI, borrow_spi, CS
from swd_readonly import readonly_session


def expected_metadata(rescue, installed=None):
    if verify(rescue)['kind']!='rescue_capture':
        raise ValueError('Wrong rescue bundle kind')
    if installed is not None:
        if verify(installed)['kind']!='migration_draft':
            raise ValueError('Wrong installed draft kind')
        previous=(installed/'nor-metadata.bin').read_bytes()
    else:
        previous=(rescue/'nor-read-a.bin').read_bytes()[0x700000:0x702000]
    if len(previous)!=8192:raise ValueError('Expected metadata must be exactly 8KiB')
    return previous


def plan(seed, previous, replace_existing=False):
    if len(seed) != 8192 or len(previous)!=8192 or (not replace_existing and previous != b'\xff' * 8192):
        raise ValueError('Require 8KiB seed and blank metadata or explicit rescue replacement')
    if any(seed[n+128:n+4096] != b'\xff' * (4096-128) for n in (0,4096)):
        raise ValueError('Only journal records may be programmed')
    return [(0x700000+n, seed[n:n+124], seed[n+124:n+128]) for n in (0,4096)]


def erase_sector(spi,address):
    if address not in (0x700000,0x701000):
        raise ValueError('Only the two fixed OTA journal sectors may be erased')
    if spi.read(5,1)[0]&1:raise RuntimeError('Unexpected busy before erase')
    spi.t.write32(CS,1<<19)
    try:spi.byte(6);spi.wait(128,0)
    finally:spi.t.write32(CS,1<<3)
    if spi.read(5,1)[0]&3!=2:raise RuntimeError('Erase write enable not accepted')
    spi.audit['transactions'].append(dict(opcode='0x20',address=address,length=4096))
    spi.t.write32(CS,1<<19)
    try:
        spi.byte(0x20)
        for shift in (16,8,0):spi.byte((address>>shift)&255)
        spi.wait(128,0)
    finally:spi.t.write32(CS,1<<3)
    deadline=time.monotonic()+3
    while spi.read(5,1)[0]&1:
        if time.monotonic()>deadline:raise TimeoutError('Journal sector erase timeout')
    for offset in range(0,4096,256):
        if spi.read(3,256,address+offset)!=b'\xff'*256:raise RuntimeError('Journal sector erase readback mismatch')


def program(spi, address, data):
    if not data or len(data) > 256 or address // 256 != (address+len(data)-1)//256:
        raise ValueError('Page bounds')
    if not 0x700000 <= address < address+len(data) <= 0x702000:
        raise ValueError('Metadata bounds')
    if spi.read(5,1)[0] & 1:
        raise RuntimeError('Unexpected busy')
    spi.t.write32(CS,1<<19)
    try: spi.byte(6); spi.wait(128,0)
    finally: spi.t.write32(CS,1<<3)
    if spi.read(5,1)[0] & 3 != 2:
        raise RuntimeError('Write enable not accepted')
    spi.audit['transactions'].append(dict(opcode='0x02',address=address,length=len(data)))
    spi.t.write32(CS,1<<19)
    try:
        spi.byte(2)
        for shift in (16,8,0): spi.byte((address>>shift)&255)
        for value in data: spi.byte(value)
        spi.wait(128,0)
    finally: spi.t.write32(CS,1<<3)
    deadline=time.monotonic()+2
    while spi.read(5,1)[0]&1:
        if time.monotonic()>deadline: raise TimeoutError('Page program timeout')
    if spi.read(3,len(data),address)!=data:
        raise RuntimeError('Page readback mismatch')


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--draft',type=Path,required=True)
    p.add_argument('--rescue',type=Path,required=True)
    p.add_argument('--uid',required=True)
    p.add_argument('--out',type=Path,required=True)
    p.add_argument('--replace-from-rescue',action='store_true',help='Explicitly allow erase of nonblank 0x700000/0x701000 sectors matching fresh rescue')
    p.add_argument('--installed-draft',type=Path,help='Explicit expected current seed after prior migration; exact 8KiB live match still mandatory')
    a=p.parse_args()
    if a.out.exists(): raise ValueError('Refuse overwrite')
    draft=verify(a.draft);rescue=verify(a.rescue)
    if draft['kind']!='migration_draft' or rescue['kind']!='rescue_capture':
        raise ValueError('Wrong bundle kinds')
    seed=(a.draft/'nor-metadata.bin').read_bytes()
    previous=expected_metadata(a.rescue,a.installed_draft)
    operations=plan(seed,previous,a.replace_from_rescue)
    audit=dict(status='started',transactions=[],scope='two fixed OTA metadata sectors only',
        erase_allowed=a.replace_from_rescue,erase=False,previous_sha256=hashlib.sha256(previous).hexdigest(),
        tool_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
        expected_source=str(a.installed_draft or a.rescue))
    try:
        with readonly_session() as session:
            t=session.target
            if bytes(t.read_memory_block8(0x1fff7a10,12)).hex()!=a.uid:
                raise RuntimeError('Wrong device')
            with borrow_spi(t,audit) as spi:
                if spi.read(0x9f,3)!=bytes.fromhex('ef4018'):
                    raise RuntimeError('Wrong NOR')
                if spi.read(5,1)[0]&0xfd or spi.read(0x35,1)[0]&0x41 or spi.read(0x15,1)[0]&4:
                    raise RuntimeError('Busy/protected; no unprotect')
                current=b''.join(spi.read(3,256,0x700000+n) for n in range(0,8192,256))
                if current!=previous: raise RuntimeError('Current NOR differs from explicit expected metadata')
                for address,body,commit in operations:
                    base=address-0x700000
                    if previous[base:base+4096]!=b'\xff'*4096:
                        erase_sector(spi,address);audit['erase']=True
                    program(spi,address,body)
                    program(spi,address+124,commit)
                actual=b''.join(spi.read(3,256,0x700000+n) for n in range(0,8192,256))
                if actual!=seed: raise RuntimeError('Full seed readback differs')
                audit['seed_sha256']=hashlib.sha256(actual).hexdigest()
            audit['core_running']=t.is_running()
            if not audit['core_running']: raise RuntimeError('Core stopped')
        audit['status']='PASS'
    except BaseException as exc:
        audit.update(status='FAILED',error=str(exc));raise
    finally:
        a.out.write_text(json.dumps(audit,indent=2)+'\n',encoding='utf-8')


if __name__=='__main__': main()
