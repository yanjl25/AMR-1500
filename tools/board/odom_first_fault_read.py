"""Read immutable first odometry discontinuity through matching ELF/HEX.

No halt, reset, RAM writes, fault clear or motion. --layout-only is offline.
"""

# Resolve both the grouped repository layout and flat exported tool bundles.
from pathlib import Path as _AMR_ToolPath
import sys as _AMR_tool_sys
_AMR_TOOLS_DIR = _AMR_ToolPath(__file__).resolve().parent
if (_AMR_TOOLS_DIR.parent / '_tool_entry.py').is_file():
    _AMR_TOOLS_DIR = _AMR_TOOLS_DIR.parent
if str(_AMR_TOOLS_DIR) not in _AMR_tool_sys.path:
    _AMR_tool_sys.path.insert(0, str(_AMR_TOOLS_DIR))

import argparse,json,hashlib
from pathlib import Path
from elftools.elf.elffile import ELFFile
from intelhex import IntelHex
from startup_read import concrete,type_size,decode,memory_allowed
from swd_readonly import readonly_session

def main():
    p=argparse.ArgumentParser(description=__doc__)
    for name in ['elf','expected-hex','out']:p.add_argument('--'+name,type=Path,required=True)
    p.add_argument('--layout-only',action='store_true');a=p.parse_args()
    if a.out.exists():raise ValueError('Refuse overwrite')
    found=[]
    with a.elf.open('rb') as f:
        elf=ELFFile(f)
        for cu in elf.get_dwarf_info().iter_CUs():
            unit=cu.get_top_DIE().attributes['DW_AT_name'].value.replace(b'\\',b'/').decode().rsplit('/',1)[-1]
            if unit!='tasks.c':continue
            for d in cu.iter_DIEs():
                name=d.attributes.get('DW_AT_name');loc=d.attributes.get('DW_AT_location')
                if d.tag!='DW_TAG_variable' or not name or name.value!=b'odom' or not loc:continue
                if len(loc.value)!=5 or loc.value[0]!=3:continue
                base=int.from_bytes(bytes(loc.value[1:]),'little');kind=concrete(d.get_DIE_from_attribute('DW_AT_type'))
                for member in kind.iter_children():
                    n=member.attributes.get('DW_AT_name')
                    if member.tag=='DW_TAG_member' and n and n.value==b'first_fault':
                        dtype=concrete(member.get_DIE_from_attribute('DW_AT_type'));size=type_size(dtype)
                        address=base+member.attributes['DW_AT_data_member_location'].value
                        if not memory_allowed(address,size):raise ValueError('Snapshot outside RAM')
                        found.append((address,size,dtype))
        if len(found)!=1:raise ValueError('ELF lacks unique first-fault snapshot; do not use old firmware layout')
        address,size,dtype=found[0]
        result=dict(elf_sha256=hashlib.sha256(a.elf.read_bytes()).hexdigest(),hex_sha256=hashlib.sha256(a.expected_hex.read_bytes()).hexdigest(),address=hex(address),bytes=size,layout_only=a.layout_only)
        if a.layout_only:result['schema']=decode(dtype,bytes(size))
        else:
            planned=IntelHex(str(a.expected_hex))
            with readonly_session() as session:
                t=session.target
                for start,end in planned.segments():
                    if not 0x08000000<=start<end<=0x08080000:raise ValueError('HEX range')
                    if bytes(t.read_memory_block8(start,end-start))!=bytes(planned.tobinarray(start=start,end=end-1)):raise ValueError('Firmware mismatch')
                first=bytes(t.read_memory_block8(address,size));second=bytes(t.read_memory_block8(address,size))
                fault=decode(dtype,second)
                if fault['valid'] and first!=second:
                    third=bytes(t.read_memory_block8(address,size))
                    if second!=third:raise RuntimeError('First fault not yet stable; retry read only')
                result.update(snapshot=fault,running=t.is_running(),status='CAPTURED' if fault['valid'] else 'NO_FIRST_FAULT_CAPTURED')
    a.out.parent.mkdir(parents=True,exist_ok=True)
    a.out.write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n',encoding='utf-8')
    print(json.dumps({k:v for k,v in result.items() if k not in ['schema','snapshot']}))

if __name__=='__main__':main()
