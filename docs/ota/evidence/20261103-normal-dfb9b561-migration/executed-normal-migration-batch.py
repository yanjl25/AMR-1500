"""One approved maintenance batch: fresh normal rescue -> sealed cf93f4bc.
No installed-draft override; all existing first-migration guards stay enabled.
"""
from pathlib import Path
import sys,json,shutil,hashlib,time
from types import SimpleNamespace
r=Path(__file__).resolve().parents[1];sys.path.insert(0,str(r/'tools'))
from ota_migration import rescue,verify
from ota_flash import require,command,resume,held,save
from ota_internal_migrate import read_flash
from swd_readonly import readonly_session
from startup_read import capture
root=r.parent/'backups/OTA迁移前/2026-11-03-normal-dfb9b561'
pack=r.parent/'deliverables/OTA联调Service修复-2026-11-03-cf93f4bc'
draft=pack/'迁移草稿'
manifest=json.loads((root/'external/manifest.json').read_text(encoding='utf-8'))
require(manifest['status']=='two_full_reads_bytewise_and_SHA256_verified','Full fresh NOR backup not complete')
require(manifest['bytewise_identical'],'NOR copies disagree')
for item in [manifest['benchmark'],*manifest['passes']]:
 require(item['configuration_restored'] and item['backup_SRAM_restored'] and item['borrowed_clocks_restored'],'Borrowed resources not restored')
identity=json.loads((root/'identity.json').read_text(encoding='utf-8'))
uid='1d003c000b51333236383138'
options=bytes.fromhex(identity['options_before'])
# Fresh read after lengthy external backup; normal source/ELF not claimed exact.
with readonly_session() as session:
 t=session.target
 require(bytes(t.read_memory_block8(0x1fff7a10,12)).hex()==uid,'Wrong MCU')
 require(t.read32(0x40021810)&128,'Physical ESTOP not asserted')
 require(not t.read32(0x40023844)&4096,'SPI now owned')
 require(bytes(t.read_memory_block8(0x1fffc000,16))==options,'Options changed')
 current=read_flash(t,1048576)
 require(current==(root/'internal-read-1.bin').read_bytes()==(root/'internal-read-2.bin').read_bytes(),'Internal image changed since double read')
 save(root/'post-backup-identity.json',dict(uid=uid,options_raw=options.hex(),estop=True,internal_matches=True,running=t.is_running(),reset=False,flash_written=False))
rescue_dir=root/'救援封存包'
rescue(SimpleNamespace(first=root/'internal-read-1.bin',second=root/'internal-read-2.bin',nor_first=root/'external/pass-1.bin',nor_second=root/'external/pass-2.bin',flash_kib=1024,board_id=uid,capture_id='20261103-normal-dfb9b561',output=rescue_dir))
verify(draft);verify(rescue_dir)
out=pack/'记录/normal-dfb9b561-migration';out.mkdir(exist_ok=False)
for n in (1,2):shutil.copy2(root/f'internal-read-{n}.bin',out/f'internal-read-{n}.bin')
plan=dict(new_version='0xcf93f4bc',new_crc32=2226787391,old_declared_version='0xdfb9b561',old_exact_source_hex_matched=False,uid=uid,
 rescue=str(rescue_dir),draft=str(draft),internal_range='0x08000000..0x0807ffff',nor_range='0x700000..0x701fff',
 internal_sha256_before=hashlib.sha256(current).hexdigest(),new_internal_sha256=hashlib.sha256((draft/'internal-merged.bin').read_bytes()).hexdigest(),
 new_metadata_sha256=hashlib.sha256((draft/'nor-metadata.bin').read_bytes()).hexdigest(),full_internal_and_full_NOR_double_backup_verified=True,
 options_preserved=True,upper_internal_preserved=True,other_nor_written=False,user_confirmed_stationary=True,old_runtime_feedback_not_claimed_verified_without_matching_ELF=True)
save(out/'plan.json',plan)
state=dict(status='fresh_rescue_verified',plan=plan)
try:
 common=['--draft',draft,'--rescue',rescue_dir,'--uid',uid]
 # Initial normal migration: no ABI2 installed image or halted QUERY assumptions.
 command('ota_metadata_install.py',[*common,'--replace-from-rescue','--out',out/'metadata-install.json'],out/'metadata-install.log')
 state['status']='metadata_written';save(out/'result.json',state)
 command('ota_internal_migrate.py',[*common,'--out',out/'internal-install.json'],out/'internal-install.log')
 state['status']='internal_written';save(out/'result.json',state)
 resume(draft,json.loads((out/'internal-install.json').read_text()),options,out)
 snap=capture(draft/'baseline/amr_firmware.elf',draft/'baseline/amr_firmware.hex',60,1,None)
 save(out/'after.json',snap);held(snap)
 state['status']='PASS_normal_to_OTA_flash_readback_and_60_held_samples_no_motion'
except BaseException as exc:
 state.update(failed_after=state['status'],status='FAILED_no_automatic_retry',error=str(exc));raise
finally:save(out/'result.json',state)
print(state['status'],flush=True)
