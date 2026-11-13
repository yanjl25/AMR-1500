"""Bounded SWD read-only stream of receive lease, motion stop and actual feedback.

No halt/reset/Flash/RAM writes or firmware trace enable. Exact HEX match first.
Double reads mark incoherent snapshots; their transitions must not be certified.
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
from pathlib import Path
import time
from elftools.elf.elffile import ELFFile
from intelhex import IntelHex
from startup_read import concrete, decode, type_size, memory_allowed
from swd_readonly import readonly_session


def layouts(elf, target_trace=False):
    wanted={('cmd_snapshot.c','s_cmd'):'command',('motion_control.c','s_status'):'motion',
            ('state_snapshot.c','s_state'):'snapshot'}
    if target_trace:wanted[('can_bus.c','s_target_submit')]='target_submit'
    found={}
    for cu in elf.get_dwarf_info().iter_CUs():
        source=cu.get_top_DIE().attributes['DW_AT_name'].value.decode().replace('\\','/').split('/')[-1]
        for die in cu.iter_DIEs():
            if die.tag!='DW_TAG_variable' or 'DW_AT_name' not in die.attributes:continue
            key=(source,die.attributes['DW_AT_name'].value.decode())
            if key not in wanted:continue
            kind=concrete(die.get_DIE_from_attribute('DW_AT_type'))
            address=int.from_bytes(bytes(die.attributes['DW_AT_location'].value[1:]),'little')
            assert memory_allowed(address,type_size(kind))
            label=wanted[key]
            if label=='snapshot':
                for member in kind.iter_children():
                    if member.tag=='DW_TAG_member' and member.attributes['DW_AT_name'].value==b'velocity':
                        address+=member.attributes['DW_AT_data_member_location'].value
                        kind=concrete(member.get_DIE_from_attribute('DW_AT_type'));break
                else:raise RuntimeError('No velocity snapshot')
                label='velocity'
            assert label not in found
            found[label]=(address,kind)
    assert set(found)==({'command','motion','velocity','target_submit'} if target_trace else {'command','motion','velocity'})
    tick=elf.get_section_by_name('.symtab').get_symbol_by_name('xTickCount')[0]['st_value']
    return found,tick


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--elf',type=Path,required=True)
    p.add_argument('--out',type=Path,required=True)
    p.add_argument('--seconds',type=float,default=300)
    p.add_argument('--target-trace',action='store_true',help='Read all-path CAN submission record from matching trace-enabled firmware')
    a=p.parse_args()
    if not 1<=a.seconds<=900:p.error('seconds范围1..900')
    if a.out.exists():p.error('不覆盖既有证据')
    expected=IntelHex(str(a.elf.with_suffix('.hex')))
    with a.elf.open('rb') as f, a.out.open('x',encoding='utf-8') as log:
        elf=ELFFile(f);variables,tick=layouts(elf,a.target_trace)
        with readonly_session() as s:
            for start,end in expected.segments():
                assert 0x08000000<=start<end<=0x08080000
                assert bytes(s.target.read_memory_block8(start,end-start))==bytes(expected.tobinarray(start=start,end=end-1)), 'HEX mismatch'
            log.write(json.dumps(dict(kind='identity',hex_sha256=hashlib.sha256(a.elf.with_suffix('.hex').read_bytes()).hexdigest(),
                scope='read-only attach, no halt/reset; RAM snapshots are not atomic across structures',
                layout={k:dict(address=v[0],bytes=type_size(v[1])) for k,v in variables.items()}))+'\n');log.flush()
            print('SWD_READY: HEX matched, read-only observer running',flush=True)
            begin=last=time.monotonic();count=0;max_gap=0
            try:
                while time.monotonic()-begin<a.seconds:
                    at=time.monotonic();max_gap=max(max_gap,at-last);last=at
                    row=dict(kind='sample',monotonic_s=at,start_us=(s.target.read32(tick)*1000)&0xffffffff,coherent={})
                    for key,(address,kind) in variables.items():
                        first=bytes(s.target.read_memory_block8(address,type_size(kind)))
                        second=bytes(s.target.read_memory_block8(address,type_size(kind)))
                        row['coherent'][key]=first==second
                        row[key]=decode(kind,second)
                    row['end_us']=(s.target.read32(tick)*1000)&0xffffffff
                    log.write(json.dumps(row)+'\n');log.flush();count+=1
                    time.sleep(max(0,.01-(time.monotonic()-at)))
            finally:
                log.write(json.dumps(dict(kind='observer_summary',samples=count,max_start_gap_s=max_gap))+'\n');log.flush()
                print(json.dumps(dict(samples=count,max_start_gap_s=max_gap)),flush=True)


if __name__=='__main__':main()
