"""Read real driver SDO/TPDO cache through SWD without triggering any polls."""
from pathlib import Path
import json,sys,time
from elftools.elf.elffile import ELFFile
fw=Path(__file__).resolve().parents[2];out=Path(__file__).resolve().parent;sys.path.insert(0,str(fw/'tools'))
from startup_read import concrete,decode,type_size,memory_allowed
from swd_readonly import readonly_session
image=fw.parent/'deliverables/velocity-topics-0.4.0-20261021-918f99a3/firmware/amr_firmware.elf'
with image.open('rb') as f:
    e=ELFFile(f);found=[]
    for cu in e.get_dwarf_info().iter_CUs():
        unit=cu.get_top_DIE().attributes['DW_AT_name'].value.replace(b'\\',b'/')
        if not unit.endswith(b'/motor_device.c'):continue
        for die in cu.iter_DIEs():
            if die.tag=='DW_TAG_variable' and die.attributes.get('DW_AT_name') and die.attributes['DW_AT_name'].value==b's_rt':found.append(die)
    assert len(found)==1;die=found[0];kind=concrete(die.get_DIE_from_attribute('DW_AT_type'))
    address=int.from_bytes(bytes(die.attributes['DW_AT_location'].value[1:]),'little');size=type_size(kind)
    assert memory_allowed(address,size)
    tick=int(e.get_section_by_name('.symtab').get_symbol_by_name('xTickCount')[0]['st_value'])
    samples=[]
    with readonly_session() as session:
        for _ in range(8):
            raw=decode(kind,bytes(session.target.read_memory_block8(address,size)))
            now=(session.target.read32(tick)*1000)&0xffffffff
            axes=[]
            for i,m in enumerate(raw):
                ages={k:(now-m[k])&0xffffffff for k in ['last_fb','last_velocity_sdo','last_position_sdo','last_target_cmd']}
                source='SDO606C' if m['velocity_sdo_seen'] and ages['last_velocity_sdo']<100000 else 'TPDO2' if m['fb_seen'] and ages['last_fb']<100000 else 'invalid'
                velocity=m['velocity_sdo'] if source=='SDO606C' else m['velocity']
                axes.append(dict(axis=i,online=m['online'],source=source,raw_velocity=velocity,ages_us=ages,
                    target_seen=m['target_cmd_seen'],target_raw=m['target_cmd'],sdo_reads=m['velocity_sdo_reads'],sdo_errors=m['velocity_sdo_errors']))
            samples.append(dict(now_us=now,axes=axes));time.sleep(.2)
result={'status':'passed' if all(a['online'] and a['source']!='invalid' and a['raw_velocity']==0 and a['target_seen'] and a['target_raw']==0 for s in samples for a in s['axes']) else 'failed',
        'scope':'point-in-time independent SWD source check; does not retroactively prove entire 70s raw source history','samples':samples}
(out/'motor-source-check.json').write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n',encoding='utf-8')
print(json.dumps({'status':result['status'],'samples':len(samples),'axes':samples[-1]['axes']},ensure_ascii=False))
raise SystemExit(result['status']!='passed')
