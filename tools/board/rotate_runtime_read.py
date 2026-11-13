"""Read running rotary runtime/config and safety snapshots. No halt/reset/writes."""

# Resolve both the grouped repository layout and flat exported tool bundles.
from pathlib import Path as _AMR_ToolPath
import sys as _AMR_tool_sys
_AMR_TOOLS_DIR = _AMR_ToolPath(__file__).resolve().parent
if (_AMR_TOOLS_DIR.parent / '_tool_entry.py').is_file():
    _AMR_TOOLS_DIR = _AMR_TOOLS_DIR.parent
if str(_AMR_TOOLS_DIR) not in _AMR_tool_sys.path:
    _AMR_tool_sys.path.insert(0, str(_AMR_TOOLS_DIR))

import argparse,hashlib,json
from pathlib import Path
from elftools.elf.elffile import ELFFile
from intelhex import IntelHex
from lift_powered_hold_read import concrete,decode
from swd_readonly import readonly_session
from rotate_startup_guard import require_age

def capture(elf_path,hex_path,layout_only=False):
    planned=IntelHex(str(hex_path));variables={}
    with Path(elf_path).open('rb') as source:
        elf=ELFFile(source);loads=[s for s in elf.iter_segments() if s['p_type']=='PT_LOAD'];checked=0
        for section in elf.iter_sections():
            if not section['sh_flags']&2 or section['sh_type']=='SHT_NOBITS' or not section['sh_size']:continue
            seg=next(s for s in loads if s['p_offset']<=section['sh_offset'] and
                section['sh_offset']+section['sh_size']<=s['p_offset']+s['p_filesz'])
            address=int(seg['p_paddr']+section['sh_offset']-seg['p_offset']);data=section.data()
            if 0x08000000<=address<0x08080000:
                assert address+len(data)<=0x08080000
                assert data==bytes(planned.tobinarray(start=address,end=address+len(data)-1)),'ELF/HEX mismatch'
                checked+=len(data)
        assert checked>0
        for cu in elf.get_dwarf_info().iter_CUs():
            unit=cu.get_top_DIE().attributes['DW_AT_name'].value.replace(b'\\',b'/').decode()
            for die in cu.iter_DIEs():
                name=die.attributes.get('DW_AT_name');loc=die.attributes.get('DW_AT_location')
                if die.tag!='DW_TAG_variable' or name is None or loc is None:continue
                name=name.value.decode();wanted=(unit.endswith('/rotate_runtime.c') and name in ('s_status','s_action')) or (
                    unit.endswith('/tasks.c') and name in ('amr_rotate_config','amr_lift_config'))
                state=unit.endswith('/state_snapshot.c') and name=='s_state'
                if not wanted and not state:continue
                assert loc.value[0]==3 and len(loc.value)==5
                address=int.from_bytes(bytes(loc.value[1:]),'little');dtype=concrete(die.get_DIE_from_attribute('DW_AT_type'))
                if state:
                    for member in dtype.iter_children():
                        if member.tag!='DW_TAG_member':continue
                        field=member.attributes['DW_AT_name'].value.decode()
                        if field not in ('safety','bms','velocity','mechanism','last_rx_seq','last_exec_seq'):continue
                        kind=concrete(member.get_DIE_from_attribute('DW_AT_type'))
                        variables['snapshot_'+field]=(address+member.attributes['DW_AT_data_member_location'].value,kind)
                else:variables[name]=(address,dtype)
        assert set(variables)=={'s_status','s_action','amr_rotate_config','amr_lift_config',
            'snapshot_safety','snapshot_bms','snapshot_velocity','snapshot_mechanism','snapshot_last_rx_seq','snapshot_last_exec_seq'}
        ticks=elf.get_section_by_name('.symtab').get_symbol_by_name('xTickCount')
        assert len(ticks)==1 and int(ticks[0]['st_size'])==4,'Expected 32-bit FreeRTOS tick counter'
        tick_address=int(ticks[0]['st_value'])
        assert 0x20000000<=tick_address<=0x2001fffc
        result=dict(hex_sha256=hashlib.sha256(Path(hex_path).read_bytes()).hexdigest(),tick_address=tick_address,
            layout={k:dict(address=a,size=t.attributes['DW_AT_byte_size'].value) for k,(a,t) in variables.items()})
        if not layout_only:
            with readonly_session() as session:
                target=session.target
                for start,end in planned.segments():
                    assert 0x08000000<=start<end<=0x08080000
                    assert bytes(target.read_memory_block8(start,end-start))==bytes(planned.tobinarray(start=start,end=end-1)),'Board HEX mismatch'
                for key,(address,dtype) in variables.items():
                    size=dtype.attributes['DW_AT_byte_size'].value
                    assert (0x20000000<=address<address+size<=0x20020000) or (0x08000000<=address<address+size<=0x08080000)
                    result[key]=decode(dtype,bytes(target.read_memory_block8(address,size)))
                result['pe2_high']=bool(target.read32(0x40021014)&4)
                result['running']=target.is_running();result['firmware_matches']=True
                # app/tasks.c now_us() is xTaskGetTickCount()*1000. Read clock
                # last: independently scheduled snapshots may be newer than
                # each other's feedback timestamps, without being in the future.
                result['now_us']=(target.read32(tick_address)*1000)&0xffffffff
    return result

def check_idle(result,held=False):
    r=result['s_status'];cfg=result['amr_rotate_config'];s=result['snapshot_safety'];b=result['snapshot_bms']
    assert result['running'] and result['firmware_matches'] and not result['pe2_high']
    assert cfg['motion_enabled'] and cfg['auto_home'] and cfg['action']['scan_speed']==5000000
    assert cfg['action']['exit_speed']==5000000 and cfg['action']['max_speed']==100000000
    assert not result['amr_lift_config']['action']['calibrated']
    assert r['motion_configured'] and not r['online'] and not r['auto_home_started']
    assert r['drive_target']==0 and r['feedback']['velocity']==0 and r['feedback']['position_valid']
    assert r['feedback']['stopped_confirmed'] and r['feedback']['holding_verified'] and not r['output_fault']
    assert r['feedback']['zero_sensor_valid'] and not r['feedback']['faults']
    assert r['action']['action_id']==0 and not r['action']['homed']
    assert s['sampled'] and s['io_valid'] and not s['bumper_front'] and not s['bumper_rear'] and not s['bms_offline']
    assert bool(s['di_bits']&0x80)==held and bool(s['estop'])==held
    if not held:assert not s['blocked_directions']&0xc0
    assert b['online'] and b['data_valid'] and b['have_sample'] and not b['charging'] and b['pack_ma']>=0
    now=result['now_us']
    require_age(now,s['stamp'],100000,'Safety sample')
    require_age(now,r['feedback']['sampled_at'],100000,'Feedback sample')
    require_age(now,b['sample_stamp'],b['sample_ttl'],'BMS sample')
    assert not result['snapshot_last_rx_seq'] and not result['snapshot_last_exec_seq']
    v=result['snapshot_velocity'];m=result['snapshot_mechanism']
    assert v['sampled'] and v['converted'] and v['left']==v['right']==0
    assert m['lift']['status_valid'] and m['lift']['state']==1 and not m['lift']['fault_code']
    assert m['rotate']['status_valid'] and m['rotate']['state']==1 and not m['rotate']['fault_code']

def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--elf',type=Path,required=True)
    p.add_argument('--expected-hex',type=Path,required=True);p.add_argument('--out',type=Path,required=True)
    p.add_argument('--expect',choices=['none','held','idle','home'],default='none');p.add_argument('--layout-only',action='store_true')
    args=p.parse_args();result=capture(args.elf,args.expected_hex,args.layout_only)
    args.out.write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n',encoding='utf-8')
    if not args.layout_only:
        if args.expect in ('held','idle'):check_idle(result,args.expect=='held')
        elif args.expect=='home':
            from rotate_startup_guard import check_center
            result['center_check']=check_center(result)
            args.out.write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n',encoding='utf-8')
    print(json.dumps(result,ensure_ascii=False))
if __name__=='__main__':main()
