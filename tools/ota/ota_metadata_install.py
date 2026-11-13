"""Maintenance-only: seed OTA journals, or explicitly replace from fresh rescue.

Default refuses nonblank metadata. Explicit --replace-from-rescue permits only
two fixed 4KiB OTA journal sectors. Never unprotect/reset/program internal Flash.
Requires verified rescue and draft; entire old 8KiB must match rescue, or an
explicit verified installed draft after a prior completed migration.
"""

# Resolve both the grouped repository layout and flat exported tool bundles.
from pathlib import Path as _AMR_ToolPath
import sys as _AMR_tool_sys
_AMR_TOOLS_DIR = _AMR_ToolPath(__file__).resolve().parent
if (_AMR_TOOLS_DIR.parent / '_tool_entry.py').is_file():
    _AMR_TOOLS_DIR = _AMR_TOOLS_DIR.parent
if str(_AMR_TOOLS_DIR) not in _AMR_tool_sys.path:
    _AMR_tool_sys.path.insert(0, str(_AMR_TOOLS_DIR))

import argparse
import hashlib
import json
import time
from pathlib import Path
from contextlib import contextmanager
from ota_migration import verify
from spiflash_read_probe import ReadSPI, borrow_spi, CS
from swd_readonly import readonly_session


@contextmanager
def metadata_pause(t,audit,enabled):
    """Explicit maintenance pause only; failed writes leave core halted for recovery."""
    if not enabled:
        yield
        return
    if not t.is_running():raise RuntimeError('Maintenance pause requires a running core')
    saved=t.read32(0xe0042008)
    audit['debug_apb1_fz_before']=saved
    t.write32(0xe0042008,saved|(1<<12))
    t.halt()
    if t.is_running():raise RuntimeError('Maintenance halt failed; no Flash operation allowed')
    audit['maintenance_halted']=True
    try:
        yield
    except BaseException:
        audit['left_halted_on_error']=True
        raise
    else:
        t.resume()
        t.write32(0xe0042008,saved)
        if t.read32(0xe0042008)!=saved or not t.is_running():
            raise RuntimeError('Maintenance resume/debug setting restore failed')
        audit['resumed_debug_restored']=True


def verify_released_boot(t, installed,allow_halted=False):
    """Only borrow Boot AF pins when the exact installed QUERY task is suspended.

    A running listener could acquire SPI concurrently, so idle clock alone is
    insufficient. Missing/unknown DWARF or task state fails before mutation.
    """
    from elftools.elf.elffile import ELFFile
    from startup_read import concrete
    from ota_trial_observe import decode
    info=json.loads((installed/'交付清单.json').read_text(encoding='utf-8'))
    h=decode(bytes(t.read_memory_block8(0x2001ff80,64)))
    if not (h.get('valid') and h.get('entered')==1 and h.get('kind')==0 and
            h.get('version')==info['baseline_version'] and h.get('crc')==info['baseline_crc32'] and
            t.read32(0xe000ed08)==0x08010000 and t.read32(0x40021810)&128):
        raise RuntimeError('Require matching baseline handoff, VTOR and asserted ESTOP')
    expected=(installed/'internal-merged.bin').read_bytes()
    actual=b''.join(bytes(t.read_memory_block8(0x08000000+n,16384)) for n in range(0,524288,16384))
    if actual!=expected:raise RuntimeError('Installed internal image changed')
    if allow_halted:
        if t.is_running():raise RuntimeError('Explicit maintenance core pause not held')
        return dict(handoff=h,maintenance_halted=True,installed_image_matches=True)
    with (installed/'baseline/amr_firmware.elf').open('rb') as f:
        elf=ELFFile(f);kind=None;at=None
        for cu in elf.get_dwarf_info().iter_CUs():
            unit=cu.get_top_DIE().attributes['DW_AT_name'].value.replace(b'\\',b'/').decode()
            for d in cu.iter_DIEs():
                n=d.attributes.get('DW_AT_name')
                if not n:continue
                if unit.endswith('/tasks.c') and d.tag=='DW_TAG_structure_type' and n.value==b'tskTaskControlBlock' and 'DW_AT_byte_size' in d.attributes:kind=d
                if unit.endswith('/ota_tcp_board.c') and d.tag=='DW_TAG_variable' and n.value==b'tcb':
                    loc=d.attributes.get('DW_AT_location')
                    if loc and len(loc.value)==5 and loc.value[0]==3:at=int.from_bytes(bytes(loc.value[1:]),'little')
        if kind is None or at is None:raise RuntimeError('Missing exact QUERY task layout')
        item=next(d for d in kind.iter_children() if d.attributes.get('DW_AT_name') and d.attributes['DW_AT_name'].value==b'xStateListItem')
        offset=int(item.attributes['DW_AT_data_member_location'].value)
        container=next(d for d in concrete(item.get_DIE_from_attribute('DW_AT_type')).iter_children()
                       if d.attributes.get('DW_AT_name') and d.attributes['DW_AT_name'].value in (b'pvContainer',b'pxContainer'))
        address=at+offset+int(container.attributes['DW_AT_data_member_location'].value)
        suspended=elf.get_section_by_name('.symtab').get_symbol_by_name('xSuspendedTaskList')[0]['st_value']
        if t.read32(address)!=suspended:raise RuntimeError('QUERY task is not suspended; do not share SPI')
    return dict(handoff=h,query_task_suspended=True,installed_image_matches=True)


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
    p.add_argument('--halt-for-metadata',action='store_true',help='Explicit maintenance pause; needs installed-draft; failures leave core halted')
    a=p.parse_args()
    if a.halt_for_metadata and not a.installed_draft:raise ValueError('Maintenance pause needs explicit installed draft')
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
            with metadata_pause(t,audit,a.halt_for_metadata):
                if a.installed_draft:
                    audit['released_boot_check']=verify_released_boot(t,a.installed_draft,a.halt_for_metadata)
                with borrow_spi(t,audit,allow_released_boot=a.installed_draft is not None) as spi:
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
