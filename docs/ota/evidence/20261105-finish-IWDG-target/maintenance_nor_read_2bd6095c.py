import argparse,json,hashlib,sys,time,os
from pathlib import Path
r=Path(__file__).resolve().parents[1];sys.path.insert(0,str(r/'tools'))
from spiflash_backup import configured_session,BatchSPI,identity
from spiflash_dma_reader import reader_type
from spiflash_read_probe import borrow_spi
from ota_metadata_install import metadata_pause,verify_released_boot
p=argparse.ArgumentParser();p.add_argument('--phase',choices=['pre-upload','post-upload'],required=True);a=p.parse_args()
root=r/f'build/ota-finish-diag-nor-{a.phase}-20261105';root.mkdir(exist_ok=False)
installed=r/'../deliverables/OTA最终校验诊断-2026-11-05-2bd6095c/迁移草稿'
pkg=(installed.parent/'实验候选-2bd6095c.pkg').read_bytes();length=(len(pkg)+4095)//4096*4096
assert 0x702000+length==0x758000
report=dict(status='started',flash_written=False,phase=a.phase,ranges={},transactions=[],scratch_backup_file=str(root/'backup-SRAM-original.bin'))
try:
 with configured_session(4000000) as session:
  t=session.target
  assert t.read32(0x40021810)&128,'ESTOP not asserted'
  with metadata_pause(t,report,True):
   verify_released_boot(t,installed,True)
   with borrow_spi(t,report,allow_released_boot=True) as slow:
    report['identity']=identity(slow)
    expected=slow.read(3,256,0x702000)
    fast=reader_type(BatchSPI)(t,report);fast.mode16()
    with fast.resources():
     assert fast.read_data(0x702000,256)==expected,'DMA/slow mismatch'
     ranges=[('metadata',0x700000,8192),('candidate',0x702000,length),('rollback',0x800000,1048576)]
     if a.phase=='pre-upload':ranges.append(('candidate-repeat',0x702000,length))
     for name,base,size in ranges:
      started=time.monotonic();data=bytearray()
      with (root/(name+'.partial')).open('xb') as out:
       for off in range(0,size,65536):
        block=fast.read_data(base+off,min(65536,size-off));data.extend(block);out.write(block)
        print(json.dumps(dict(name=name,bytes=len(data),total=size)),flush=True)
       out.flush();os.fsync(out.fileno())
      assert len(data)==size
      (root/(name+'.partial')).rename(root/(name+'.bin'))
      report['ranges'][name]=dict(base=hex(base),bytes=size,sha256=hashlib.sha256(data).hexdigest(),elapsed_s=time.monotonic()-started)
   assert report['configuration_restored'] and report['backup_SRAM_restored']
  assert t.is_running() and t.read32(0x40021810)&128
 assert (root/'metadata.bin').read_bytes()==(installed/'nor-metadata.bin').read_bytes(),'Metadata changed'
 if a.phase=='pre-upload':
  assert (root/'candidate.bin').read_bytes()==(root/'candidate-repeat.bin').read_bytes()
 else:
  before=r/'build/ota-finish-diag-nor-pre-upload-20261105'
  assert (root/'rollback.bin').read_bytes()==(before/'rollback.bin').read_bytes(),'Rollback region changed'
  candidate=(root/'candidate.bin').read_bytes()
  prefix=next((i for i,(x,y) in enumerate(zip(candidate,pkg)) if x!=y),len(pkg))
  report['candidate_package_exact']=candidate[:len(pkg)]==pkg
  report['candidate_matching_prefix_bytes']=prefix
  report['candidate_trailing_erased']=candidate[len(pkg):]==bytes([255])*(length-len(pkg))
  if prefix<len(pkg):report['candidate_first_difference']=dict(offset=prefix,actual=candidate[prefix],expected=pkg[prefix])
 report['status']='PASS_read_capture_metadata_rollback_unchanged_resources_restored_candidate_result_separate'
finally:
 (root/'result.json').write_text(json.dumps(report,indent=2)+'\n')
print(json.dumps({k:report[k] for k in ['status','ranges','configuration_restored','backup_SRAM_restored','resumed_debug_restored']}))
