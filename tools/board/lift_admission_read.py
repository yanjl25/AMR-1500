"""Read-only SWD admission diagnostics; no halt/reset, output or RAM writes."""

# Resolve both the grouped repository layout and flat exported tool bundles.
from pathlib import Path as _AMR_ToolPath
import sys as _AMR_tool_sys
_AMR_TOOLS_DIR = _AMR_ToolPath(__file__).resolve().parent
if (_AMR_TOOLS_DIR.parent / '_tool_entry.py').is_file():
    _AMR_TOOLS_DIR = _AMR_TOOLS_DIR.parent
if str(_AMR_TOOLS_DIR) not in _AMR_tool_sys.path:
    _AMR_tool_sys.path.insert(0, str(_AMR_TOOLS_DIR))

import argparse,json
from pathlib import Path
from elftools.elf.elffile import ELFFile
from lift_powered_hold_read import concrete,decode
from swd_readonly import readonly_session

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--elf',required=True);p.add_argument('--out',required=True)
    args=p.parse_args();fields={}
    names={'active','accepted','rejected','last_reject_reason','last_business_id','next_internal_id',
           'last_not_ready_bits','last_admission_now','last_feedback_stamp','last_safety_stamp'}
    with Path(args.elf).open('rb') as source:
        elf=ELFFile(source)
        for cu in elf.get_dwarf_info().iter_CUs():
            if not cu.get_top_DIE().attributes['DW_AT_name'].value.replace(b'\\',b'/').endswith(b'/lift_ros_action.c'):continue
            for die in cu.iter_DIEs():
                name=die.attributes.get('DW_AT_name')
                if die.tag!='DW_TAG_variable' or name is None or name.value!=b's_link':continue
                loc=die.attributes['DW_AT_location'].value
                assert loc[0]==3 and len(loc)==5
                base=int.from_bytes(bytes(loc[1:]),'little')
                dtype=concrete(die.get_DIE_from_attribute('DW_AT_type'))
                for member in dtype.iter_children():
                    name=member.attributes.get('DW_AT_name')
                    if member.tag=='DW_TAG_member' and name and name.value.decode() in names:
                        kind=concrete(member.get_DIE_from_attribute('DW_AT_type'))
                        address=base+member.attributes['DW_AT_data_member_location'].value
                        assert 0x20000000<=address<address+kind.attributes['DW_AT_byte_size'].value<=0x20020000
                        fields[name.value.decode()]=(address,kind)
        assert set(fields)==names,'Unexpected diagnostics layout'
        with readonly_session() as session:
            for retry in range(10):
                def read():
                    return {name:decode(kind,bytes(session.target.read_memory_block8(address,kind.attributes['DW_AT_byte_size'].value)))
                            for name,(address,kind) in fields.items()}
                row=read()
                if row==read():break
            else:raise RuntimeError('Admission diagnostics changed during read')
    Path(args.out).write_text(json.dumps(row,indent=2)+'\n',encoding='utf-8')
    print(json.dumps(row))

if __name__=='__main__':main()
