"""Read-only HOF2/tick trace; optional explicit software reset of readonly image.

No movement, Flash writes, IN03 or latch clearing. A HOF match alone is not an
installation verdict: pair this trace with actual NOR metadata/image readback.
"""

# Resolve both the grouped repository layout and flat exported tool bundles.
from pathlib import Path as _AMR_ToolPath
import sys as _AMR_tool_sys
_AMR_TOOLS_DIR = _AMR_ToolPath(__file__).resolve().parent
if (_AMR_TOOLS_DIR.parent / '_tool_entry.py').is_file():
    _AMR_TOOLS_DIR = _AMR_TOOLS_DIR.parent
if str(_AMR_TOOLS_DIR) not in _AMR_tool_sys.path:
    _AMR_tool_sys.path.insert(0, str(_AMR_TOOLS_DIR))

import argparse,json,time,zlib
from pathlib import Path
from elftools.elf.elffile import ELFFile
from pyocd.core.target import Target
from swd_readonly import readonly_session
from ota_migration import verify
from lift_powered_hold_read import concrete

def health_fields(path):
    wanted={('startup_board.c','s_input'):['drives_valid','drives_healthy','io_valid','config_valid','system_healthy'],
            ('ota_trial_board.c','s_trial'):['started_ms','previous_ms','have_sample','tracking']}
    fields={}
    with path.open('rb') as f:
        elf=ELFFile(f)
        for cu in elf.get_dwarf_info().iter_CUs():
            unit=cu.get_top_DIE().attributes['DW_AT_name'].value.replace(b'\\',b'/').decode().rsplit('/',1)[-1]
            for die in cu.iter_DIEs():
                name=die.attributes.get('DW_AT_name');loc=die.attributes.get('DW_AT_location')
                if die.tag!='DW_TAG_variable' or not name or (unit,name.value.decode()) not in wanted:continue
                if not loc or len(loc.value)!=5 or loc.value[0]!=3:raise ValueError('Unsupported health symbol')
                base=int.from_bytes(bytes(loc.value[1:]),'little')
                kind=concrete(die.get_DIE_from_attribute('DW_AT_type'))
                for child in kind.iter_children():
                    key=child.attributes.get('DW_AT_name')
                    if child.tag!='DW_TAG_member' or not key or key.value.decode() not in wanted[(unit,name.value.decode())]:continue
                    offset=child.attributes['DW_AT_data_member_location'].value
                    size=concrete(child.get_DIE_from_attribute('DW_AT_type')).attributes['DW_AT_byte_size'].value
                    address=base+offset
                    if size not in (1,2,4) or not (0x20000000<=address<address+size<=0x2001ff80 or 0x10000000<=address<address+size<=0x10010000):raise ValueError('Health address bounds')
                    fields[name.value.decode()+'.'+key.value.decode()]=(address,size)
    if len(fields)!=9:raise ValueError('Missing health symbols')
    return fields

def decode(raw):
    if len(raw)!=64 or raw[:4]!=b'HOF2' or int.from_bytes(raw[4:8],'little')!=2 or zlib.crc32(raw[:60])!=int.from_bytes(raw[60:64],'little'):
        return dict(valid=False,raw=raw.hex())
    get=lambda n:int.from_bytes(raw[n:n+4],'little')
    if get(8)>3 or get(44)>1 or any(raw[48:60]) or get(32)!=401 or get(36)!=0x08010000 or not 512<=get(20)<=448*1024:
        return dict(valid=False,raw=raw.hex())
    return dict(valid=True,kind=get(8),epoch=get(12),generation=get(16),size=get(20),crc=get(24),version=get(28),entered=get(44))

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--draft',type=Path,required=True);p.add_argument('--out',type=Path,required=True)
    p.add_argument('--uid',required=True);p.add_argument('--reset',action='store_true')
    p.add_argument('--seconds',type=int,default=420)
    p.add_argument('--expect-kind',type=int,choices=[2,3],required=True)
    p.add_argument('--expect-version',type=int,required=True);p.add_argument('--trial-version',type=int,required=True)
    p.add_argument('--fallback-draft',type=Path)
    a=p.parse_args()
    if a.out.exists() or not 1<=a.seconds<=600:raise ValueError('Output exists or time bounds')
    if verify(a.draft)['kind']!='migration_draft':raise ValueError('Require readonly draft')
    with (a.draft/'baseline/amr_firmware.elf').open('rb') as f:
        elf=ELFFile(f);syms=elf.get_section_by_name('.symtab')
        tick=syms.get_symbol_by_name('xTickCount')[0]['st_value'];phase=syms.get_symbol_by_name('amr_ota_app_phase')[0]
        phase_at,phase_size=phase['st_value'],phase['st_size']
    fallback=(tick,phase_at,phase_size)
    candidate_health=health_fields(a.draft/'baseline/amr_firmware.elf')
    if a.fallback_draft:
        if verify(a.fallback_draft)['kind']!='migration_draft':raise ValueError('Require readonly fallback')
        with (a.fallback_draft/'baseline/amr_firmware.elf').open('rb') as f:
            sym=ELFFile(f).get_section_by_name('.symtab');ph=sym.get_symbol_by_name('amr_ota_app_phase')[0]
            fallback=(sym.get_symbol_by_name('xTickCount')[0]['st_value'],ph['st_value'],ph['st_size'])
    report=dict(status='started',samples=[],reset_requested=a.reset,seen_trial=False)
    stable=0
    try:
        with readonly_session() as session:
            t=session.target
            if bytes(t.read_memory_block8(0x1fff7a10,12)).hex()!=a.uid:raise RuntimeError('Wrong MCU')
            if not t.read32(0x40021810)&128:raise RuntimeError('ESTOP not asserted')
            report['before']=decode(bytes(t.read_memory_block8(0x2001ff80,64)))
            if a.reset and (t.read32(0xe000ed08)!=0x08010000 or
                            not report['before'].get('valid') or
                            report['before'].get('entered')!=1 or
                            report['before'].get('kind')==1):
                raise RuntimeError('Already installing/trial or invalid app; refuse extra reset')
            start=time.monotonic()
            if a.reset:
                t.reset(Target.ResetType.SYSRESETREQ)
                if not t.is_running():t.resume()
            while time.monotonic()-start<a.seconds:
                h=decode(bytes(t.read_memory_block8(0x2001ff80,64)))
                row=dict(elapsed_s=round(time.monotonic()-start,3),running=t.is_running(),vtor=hex(t.read32(0xe000ed08)),rcc_csr=hex(t.read32(0x40023874)),handoff=h)
                if row['vtor']=='0x8010000' and h.get('valid') and h.get('entered')==1:
                    ta,pa,ps=fallback if h['kind']==3 else (tick,phase_at,phase_size)
                    row['tick']=t.read32(ta);row['trial_phase']=int.from_bytes(bytes(t.read_memory_block8(pa,ps)),'little')
                    if h['kind']==1 and h['version']==a.trial_version:report['seen_trial']=True
                    if h['kind']==1:
                        row['health']={name:int.from_bytes(bytes(t.read_memory_block8(addr,size)),'little') for name,(addr,size) in candidate_health.items()}
                    if h['kind']==a.expect_kind and h['version']==a.expect_version and row['tick']>=1000:stable+=1
                    else:stable=0
                else:stable=0
                report['samples'].append(row)
                a.out.write_text(json.dumps(report,indent=2)+'\n',encoding='utf-8')
                if len(report['samples'])%4==1 or stable:
                    print(json.dumps(row),flush=True)
                if stable>=3:
                    if not report['seen_trial']:raise RuntimeError('Expected trial was not observed')
                    report['status']='PASS_EXPECTED_HANDOFF_OBSERVED';break
                time.sleep(.5)
            if report['status']=='started':raise TimeoutError('Expected handoff not observed')
    except BaseException as exc:report.update(status='FAILED',error=str(exc));raise
    finally:a.out.write_text(json.dumps(report,indent=2)+'\n',encoding='utf-8')

if __name__=='__main__':main()
