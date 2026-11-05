import sys,json,time,argparse
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
from elftools.elf.elffile import ELFFile
from startup_read import decode,type_size
from swd_readonly import readonly_session
p=argparse.ArgumentParser();p.add_argument('--out',required=True);p.add_argument('--rounds',type=int,default=3);p.add_argument('--interval',type=float,default=.1);a=p.parse_args()
r=Path(__file__).resolve().parents[1]
fpath=r/'../deliverables/OTA实验预算300秒-2026-11-05-457b8e5d/迁移草稿/baseline/amr_firmware.elf'
with fpath.open('rb') as f:
 elf=ELFFile(f);found={}
 wanted={'ota_maintenance_board.c':['maintenance','initialized','last_command_reason','request','first_fault'],'ota_tcp_board.c':['storage','worker','amr_ota_tcp_stack_free_bytes','amr_ota_tcp_profile'],'ota_trial_board.c':['amr_ota_app_phase'],'startup_supervisor.c':['s_status','s_core'],'startup_board.c':['s_input']}
 for cu in elf.get_dwarf_info().iter_CUs():
  unit=cu.get_top_DIE().attributes['DW_AT_name'].value.replace(b'\\',b'/').decode().split('/')[-1]
  if unit not in wanted:continue
  for d in cu.iter_DIEs():
   n=d.attributes.get('DW_AT_name');loc=d.attributes.get('DW_AT_location')
   if d.tag=='DW_TAG_variable' and n and n.value.decode() in wanted[unit] and loc and len(loc.value)==5 and loc.value[0]==3:
    found[unit+'/'+n.value.decode()]=(int.from_bytes(bytes(loc.value[1:]),'little'),d.get_DIE_from_attribute('DW_AT_type'))
 assert 'ota_maintenance_board.c/maintenance' in found
 rows=[]
 with readonly_session() as s:
  for i in range(a.rounds):
   row={k:decode(kind,bytes(s.target.read_memory_block8(at,type_size(kind)))) for k,(at,kind) in found.items()}
   row['physical_estop']=bool(s.target.read32(0x40021810)&128)
   row['spi1_clock_enabled']=bool(s.target.read32(0x40023844)&4096)
   row['vtor']=s.target.read32(0xe000ed08);row['running']=s.target.is_running()
   rows.append(row)
   if i+1<a.rounds:time.sleep(a.interval)
 out=r/a.out
 if out.exists():raise RuntimeError('Evidence output already exists')
 out.write_text(json.dumps(rows,indent=2)+'\n')
 for row in rows:
  m=row['ota_maintenance_board.c/maintenance'];st=row['ota_tcp_board.c/storage'];sup=row['startup_supervisor.c/s_status']
  print(json.dumps(dict(maintenance=m,permits=sup['decision']['permits'],physical_estop=row['physical_estop'],spi_clock=row['spi1_clock_enabled'],storage={k:st[k] for k in ['owner','initialized','verified','port_saved','port_failed']},stack_free=row['ota_tcp_board.c/amr_ota_tcp_stack_free_bytes'])))
