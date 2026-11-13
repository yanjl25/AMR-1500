"""SWD maintenance update of a sealed supervised OTA bundle. Default: offline plan.

Only lower 512KiB internal Flash and 8KiB OTA journals may change. No motion,
IN03, Agent manipulation, protection changes, chip erase or automatic retries.
Requires an exact installed bundle and a verified historical full rescue; saves
fresh double reads of every overwritten region plus the full internal Flash.
Other NOR regions are NOT freshly backed up by this tool.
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
import subprocess
import sys
import time
from pathlib import Path

from ota_migration import verify

PROBE = '48FE52963630'
UID = '1d003c000b51333236383138'


def require(value, message):
    if not value:
        raise RuntimeError(message)


def held(snapshot):
    require(snapshot.get('firmware_matches'), 'Firmware identity not verified')
    for row in snapshot['samples']:
        s = row['supervisor']; a = row['snapshot']['safety']
        v = row['snapshot']['velocity']; clocks = row['observed_us']
        fresh = lambda key, stamp, ttl: ((clocks[key]-stamp) & 0xffffffff) < ttl
        require(row['running'] and s['enabled'] and s['have_sample'] and
                s['decision']['permits'] == 0 and fresh('supervisor', s['stamp'], 30000),
                'Startup supervision not fresh or motion permitted')
        require(a['sampled'] and a['io_valid'] and a['estop'] and a['di_bits'] & 128
                and fresh('snapshot', a['stamp'], 100000), 'Physical ESTOP not fresh/asserted')
        require(v['sampled'] and v['converted'] and v['left'] == v['right'] == 0
                and all(fresh('snapshot', v[k], 150000) for k in ('left_stamp', 'right_stamp')),
                'Measured wheel zero feedback missing/stale')
        for key in ('lift', 'rotate'):
            x = row[key]; f = x['feedback']
            require(f['position_valid'] and f['stopped_confirmed'] and f['holding_verified']
                    and x['drive_target'] == f['velocity'] == 0 and not f['faults']
                    and not x['output_fault'] and fresh(key, f['sampled_at'], 100000),
                    key + ' not freshly stopped/holding')


def bundle_info(path):
    verify(path)
    return json.loads((path/'交付清单.json').read_text(encoding='utf-8'))


def offline(draft, installed, rescue):
    new, old, recovery = bundle_info(draft), bundle_info(installed), bundle_info(rescue)
    require(new['kind'] == old['kind'] == 'migration_draft' and
            recovery['kind'] == 'rescue_capture', 'Wrong bundle types')
    require(new.get('application_policy') in ('integration-query','integration-upload') and
            old.get('application_policy') in ('integration-query','integration-upload'),
            'Only explicit supervised QUERY or laboratory maintenance-upload bundles supported')
    require(new['boot_abi'] == old['boot_abi'] == 2 and
            not new.get('network_reset_allowed') and
            (new.get('network_query_only') if new['application_policy']=='integration-query' else
             new.get('network_upload_allowed') and not new.get('network_stage_allowed')),
            'Unsupported Boot ABI or network policy')
    return dict(new_version=hex(new['baseline_version']), old_version=hex(old['baseline_version']),
                internal_range='0x08000000..0x0807ffff', nor_range='0x700000..0x701fff',
                upper_internal_preserved=True, other_nor_written=False, options_written=False,
                fresh_backup_scope='full internal 1MiB + overwritten NOR 8KiB only',
                new_application_policy=new['application_policy'])


def save(path, value):
    path.write_text(json.dumps(value, ensure_ascii=False, indent=2)+'\n', encoding='utf-8')


def assert_estop(t):
    """Reset GPIO clocks may be off; never interpret an unclocked IDR as DI.

    Running firmware owns RCC: wait for its initialization. A halted reset core
    permits only a saved/restored GPIOG clock enable; PG7 must remain input.
    No pin mode/pull/output, reset or resume changes occur here.
    """
    clock = 0x40023830; bit = 1 << 6
    end = time.monotonic()+10
    while t.is_running() and not t.read32(clock) & bit:
        require(time.monotonic() < end, 'Running firmware did not initialize GPIOG')
        time.sleep(.05)
    saved = t.read32(clock); borrowed = not saved & bit
    if borrowed:
        require(not t.is_running(), 'GPIO clock ownership changed')
        t.write32(clock, saved | bit); t.read32(clock)
    try:
        require((t.read32(0x40021800) >> 14) & 3 == 0, 'PG7 not configured as input')
        for _ in range(3):
            require(t.read32(0x40021810) & 128, 'Physical ESTOP not asserted')
            time.sleep(.01)
    finally:
        if borrowed:
            t.write32(clock, saved)
            require(t.read32(clock) == saved, 'GPIOG clock restore failed')


def command(tool, args, out):
    with out.open('x', encoding='utf-8') as log:
        subprocess.run([sys.executable, str(_AMR_TOOLS_DIR/tool), *map(str, args)],
                       stdout=log, stderr=subprocess.STDOUT, check=True)


def backup(installed, rescue, out):
    from swd_readonly import readonly_session
    from spiflash_read_probe import borrow_spi
    from ota_metadata_install import metadata_pause, verify_released_boot
    from ota_internal_migrate import read_flash
    original = (rescue/'internal-read-a.bin').read_bytes()
    require(len(original) == 1048576, 'Require full 1MiB historical rescue')
    expected = (installed/'internal-merged.bin').read_bytes()+original[524288:]
    audit = dict(transactions=[])
    with readonly_session(PROBE) as session:
        t = session.target
        require(bytes(t.read_memory_block8(0x1fff7a10, 12)).hex() == UID, 'Wrong MCU')
        options = bytes(t.read_memory_block8(0x1fffc000, 16))
        require(t.read32(0x40021810) & 128, 'ESTOP not asserted')
        require(not t.read32(0x40023844) & 4096,
                'SPI1 currently application-owned; stop before maintenance halt')
        for index in (1, 2):
            value = read_flash(t, 1048576)
            (out/f'internal-read-{index}.bin').write_bytes(value)
            require(value == expected, 'Installed image/upper Flash changed; stop')
        # A live QUERY owner is never displaced. Enabled SPI remains a hard stop.
        with metadata_pause(t, audit, True):
            verify_released_boot(t, installed, True)
            with borrow_spi(t, audit, allow_released_boot=True) as spi:
                require(spi.read(0x9f, 3) == bytes.fromhex('ef4018'), 'Unexpected NOR')
                require(not (spi.read(5, 1)[0] & 1), 'NOR busy')
                for index in (1, 2):
                    value = b''.join(spi.read(3, 256, 0x700000+n) for n in range(0, 8192, 256))
                    (out/f'nor-metadata-read-{index}.bin').write_bytes(value)
                    require(value == (installed/'nor-metadata.bin').read_bytes(),
                            'Live metadata differs; do not replace active OTA state')
        require(bytes(t.read_memory_block8(0x1fffc000, 16)) == options, 'Options changed')
    save(out/'backup.json', dict(options_raw=options.hex(), spi=audit,
         files={p.name: hashlib.sha256(p.read_bytes()).hexdigest() for p in out.glob('*read-*.bin')}))
    return options


def resume(draft, report, options, out):
    from swd_readonly import probe_exclusive
    from pyocd.core.helpers import ConnectHelper
    from ota_internal_migrate import read_flash
    with probe_exclusive(PROBE):
        s = ConnectHelper.session_with_chosen_probe(blocking=False, unique_id=PROBE,
            target_override='stm32f407zetx', options=dict(connect_mode='attach',
                resume_on_disconnect=False, auto_unlock=False))
        require(s is not None, 'Probe unavailable')
        with s:
            t = s.target
            require(bytes(t.read_memory_block8(0x1fff7a10, 12)).hex() == UID, 'Wrong MCU')
            require(bytes(t.read_memory_block8(0x1fffc000, 16)) == options, 'Options changed')
            require(read_flash(t, 1048576) == (draft/'internal-merged.bin').read_bytes()+
                    (out/'internal-read-1.bin').read_bytes()[524288:],
                    'New image mismatch before startup')
            assert_estop(t)
            state = dict(already_running=t.is_running(), explicit_resume=False, samples=[])
            if not state['already_running']:
                t.resume(); state['explicit_resume'] = True
            try:
                for _ in range(12):
                    time.sleep(1)
                    require(t.is_running(), 'Unexpected halted core; no retry')
                    require(t.read32(0x40021810) & 128, 'ESTOP released during startup')
                    state['samples'].append(dict(vtor=hex(t.read32(0xe000ed08)),
                        handoff=bytes(t.read_memory_block8(0x2001ff80, 64)).hex()))
                t.write32(0xe0042008, report['debug_apb1_fz_before'])
                require(t.read32(0xe0042008) == report['debug_apb1_fz_before'], 'Debug restore failed')
            finally:
                save(out/'startup-resume.json', state)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    for name in ('draft', 'installed-draft', 'rescue', 'out'):
        p.add_argument('--'+name, type=Path, required=True)
    p.add_argument('--execute', action='store_true', help='Explicit flash/reset authorization; otherwise offline only')
    p.add_argument('--complete-startup', action='store_true',
                   help='No Flash writes: complete an explicitly recorded internal_written startup failure')
    a = p.parse_args()
    if a.execute and a.complete_startup:
        p.error('Choose execute or complete-startup')
    if a.out.exists() and not a.complete_startup:
        p.error('Output directory already exists; no overwrite/retry')
    plan = offline(a.draft, a.installed_draft, a.rescue)
    if a.complete_startup:
        old = json.loads((a.out/'result.json').read_text(encoding='utf-8'))
        require(old.get('failed_after') == 'internal_written' and old['plan'] == plan,
                'Not a matching recorded post-write startup failure')
        report = json.loads((a.out/'internal-install.json').read_text(encoding='utf-8'))
        require(report['status'] == 'PASS_programmed_verified_left_halted', 'Missing verified write')
        result_path = a.out/'startup-completion-result.json'
        require(not result_path.exists() and not (a.out/'after.json').exists(), 'Completion already attempted')
        result = dict(status='STARTED_no_flash_writes', original_failure_retained=True)
        save(result_path, result)
        try:
            from startup_read import capture
            options = bytes.fromhex(json.loads((a.out/'backup.json').read_text())['options_raw'])
            resume(a.draft, report, options, a.out)
            snap = capture(a.draft/'baseline/amr_firmware.elf', a.draft/'baseline/amr_firmware.hex', 60, 1, None)
            save(a.out/'after.json', snap); held(snap)
            result['status'] = 'PASS_verified_image_startup_and_60_samples_held_no_flash_writes'
        except BaseException as exc:
            result.update(status='FAILED_no_retry', error=str(exc)); raise
        finally:
            save(result_path, result)
        print(result['status'], flush=True)
        return
    a.out.mkdir(parents=True)
    state = dict(plan=plan, execute=a.execute, status='offline_plan_only')
    save(a.out/'result.json', state)
    print(json.dumps(state, ensure_ascii=False), flush=True)
    if not a.execute:
        return
    try:
        from startup_read import capture
        snap = capture(a.installed_draft/'baseline/amr_firmware.elf',
                       a.installed_draft/'baseline/amr_firmware.hex', 3, 1, None)
        save(a.out/'before.json', snap); held(snap)
        options = backup(a.installed_draft, a.rescue, a.out)
        state['status'] = 'backup_verified'; save(a.out/'result.json', state)
        common = ['--draft', a.draft, '--installed-draft', a.installed_draft,
                  '--rescue', a.rescue, '--uid', UID]
        command('ota_metadata_install.py', [*common, '--replace-from-rescue', '--halt-for-metadata',
                '--out', a.out/'metadata-install.json'], a.out/'metadata-install.log')
        state['status'] = 'metadata_written'; save(a.out/'result.json', state)
        command('ota_internal_migrate.py', [*common, '--out', a.out/'internal-install.json'],
                a.out/'internal-install.log')
        state['status'] = 'internal_written'; save(a.out/'result.json', state)
        resume(a.draft, json.loads((a.out/'internal-install.json').read_text()), options, a.out)
        snap = capture(a.draft/'baseline/amr_firmware.elf', a.draft/'baseline/amr_firmware.hex', 60, 1, None)
        save(a.out/'after.json', snap); held(snap)
        state['status'] = 'PASS_flash_readback_and_60_samples_held_no_motion_test'
    except BaseException as exc:
        state['failed_after'] = state['status']; state['status'] = 'FAILED_no_automatic_retry_or_rollback'
        state['error'] = str(exc)
        raise
    finally:
        save(a.out/'result.json', state)
    print(state['status'], flush=True)


if __name__ == '__main__':
    main()
