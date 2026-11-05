import sys,json,time,argparse,hashlib
from pathlib import Path
r=Path(__file__).resolve().parents[1];sys.path.insert(0,str(r/'tools'))
from elftools.elf.elffile import ELFFile
from intelhex import IntelHex
from startup_read import decode,type_size,memory_allowed
from swd_readonly import readonly_session
p=argparse.ArgumentParser();p.add_argument('--out',required=True);a=p.parse_args();out=Path(a.out);assert not out.exists()
base=r/'../deliverables/OTA实验预算300秒-2026-11-05-457b8e5d/迁移草稿/baseline'
found={}
with (base/'amr_firmware.elf').open('rb') as f:
 elf=ELFFile(f)
 for cu in elf.get_dwarf_info().iter_CUs():
  unit=cu.get_top_DIE().attributes['DW_AT_name'].value.replace(b'\\',b'/').decode().split('/')[-1]
  if unit!='ethernetif.c':continue
  for d in cu.iter_DIEs():
   n=d.attributes.get('DW_AT_name');loc=d.attributes.get('DW_AT_location')
   if d.tag=='DW_TAG_variable' and n and n.value.decode() in ['s_eth','s_tx_desc','s_rx_desc','s_stats'] and loc and len(loc.value)==5 and loc.value[0]==3:
    found[n.value.decode()]=(int.from_bytes(bytes(loc.value[1:]),'little'),d.get_DIE_from_attribute('DW_AT_type'))
 assert len(found)==4
 hexfile=IntelHex(str(base/'amr_firmware.hex'));rows=[]
 with readonly_session() as s:
  t=s.target
  for lo,hi in hexfile.segments():
   assert 0x08000000<=lo<hi<=0x08080000
   assert bytes(t.read_memory_block8(lo,hi-lo))==bytes(hexfile.tobinarray(start=lo,end=hi-1))
  for i in range(3):
   row={}
   for name,(at,kind) in found.items():
    size=type_size(kind);assert memory_allowed(at,size);row[name]=decode(kind,bytes(t.read_memory_block8(at,size)))
   row['registers']={name:t.read32(at) for name,at in [('MACCR',0x40028000),('DMASR',0x40029014),('DMAOMR',0x40029018),('DMACHTDR',0x40029048)]}
   row['physical_estop']=bool(t.read32(0x40021810)&128);row['running']=t.is_running();rows.append(row);time.sleep(1)
 result={'version':'0x457b8e5d','firmware_matches':True,'hex_sha256':hashlib.sha256((base/'amr_firmware.hex').read_bytes()).hexdigest(),'samples':rows}
 out.write_text(json.dumps(result,indent=2)+'\n',encoding='utf-8')
 for x in rows:print(json.dumps({'TX_frames':x['s_stats']['tx_frames'],'TX_timeouts':x['s_stats']['tx_timeout'],'DMA_errors':x['s_stats']['dma_errors'],'TCH_all':all(d['DESC0']&0x100000 for d in x['s_tx_desc']),'current_tx_in_ring':x['registers']['DMACHTDR'] in x['s_eth']['TxDescList']['TxDesc'],'physical_estop':x['physical_estop']}))
