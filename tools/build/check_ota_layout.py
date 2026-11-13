"""Inspect built ARM ELF layout and early vector relocation; never flashes it."""

# Resolve both the grouped repository layout and flat exported tool bundles.
from pathlib import Path as _AMR_ToolPath
import sys as _AMR_tool_sys
_AMR_TOOLS_DIR = _AMR_ToolPath(__file__).resolve().parent
if (_AMR_TOOLS_DIR.parent / '_tool_entry.py').is_file():
    _AMR_TOOLS_DIR = _AMR_TOOLS_DIR.parent
if str(_AMR_TOOLS_DIR) not in _AMR_tool_sys.path:
    _AMR_tool_sys.path.insert(0, str(_AMR_TOOLS_DIR))

import argparse
import json
import re
import struct
import subprocess
from pathlib import Path


def check(path, offset, objdump, boot=False, migration=False, storage=False,integration=False,upload=False):
    data = path.read_bytes()
    if data[:7] != b'\x7fELF\x01\x01\x01':
        raise ValueError('Expected ELF32 little-endian')
    header = struct.unpack_from('<16sHHIIIIIHHHHHH', data)
    if header[1:3] != (2, 40):
        raise ValueError('Expected ARM executable')
    sections = [struct.unpack_from('<10I', data, header[6] + i * header[11])
                for i in range(header[12])]
    strings = sections[header[13]]
    names = data[strings[4]:strings[4] + strings[5]]

    def text(table, start):
        end = table.index(0, start)
        return table[start:end].decode('ascii')

    by_name = {text(names, section[0]): section for section in sections}
    if not boot:
        retained=by_name.get('.trace_retained')
        if retained is not None:
            if retained[1]!=8 or retained[3]!=0x1000FC00 or retained[5]>1024:
                raise ValueError('Trace journal must be NOLOAD/NOBITS in reserved final CCM KiB')
            ccm=by_name.get('.ccmram')
            if ccm and ccm[3]+ccm[5]>retained[3]:
                raise ValueError('Normal CCM storage overlaps reset evidence journal')
    vector = by_name['.isr_vector']
    base = 0x08010000 if offset else 0x08000000
    limit = 0x08010000 if boot else 0x08080000
    if vector[3] != base or vector[5] < 0x188:
        raise ValueError('Incorrect vector address/size')
    stack, reset = struct.unpack_from('<II', data, vector[4])
    expected_stack = 0x2001FF80 if (offset or boot) else 0x20020000
    if stack != expected_stack or not reset & 1:
        raise ValueError('Unexpected initial MSP/Reset vector')
    symbols = {}
    for section in sections:
        if section[1] != 2:
            continue
        strings = sections[section[6]]
        table = data[strings[4]:strings[4] + strings[5]]
        for pos in range(section[4], section[4] + section[5], section[9]):
            name, value, *_ = struct.unpack_from('<IIIBBH', data, pos)
            symbols[text(table, name)] = value
    if symbols['g_pfnVectors'] != base or (symbols['Reset_Handler'] & ~1) != (reset & ~1):
        raise ValueError('Vector symbol/Reset_Handler mismatch')
    if bool('__wrap_SystemInit' in symbols) != offset:
        raise ValueError('Unexpected SystemInit wrapping mode')
    def symbol_word(name):
        address = symbols[name]
        for section in sections:
            if section[1] == 1 and section[3] <= address <= section[3] + section[5] - 4:
                return struct.unpack_from('<I', data, section[4] + address - section[3])[0]
        raise ValueError('Policy marker has no initialized ELF storage')

    if offset:
        marker = symbol_word('amr_ota_migration_readonly_marker')
        if marker != (0x4D494752 if migration else 0):
            raise ValueError('Wrong motion policy: migration and normal application are not interchangeable')
    unsigned_lab = None
    if boot:
        marker = symbol_word('amr_boot_policy_marker')
        if marker not in (0x4C414232, 0x44454E59):
            raise ValueError('Unknown Boot unsigned policy')
        unsigned_lab = marker == 0x4C414232
    if offset or boot:
        if symbols.get('__amr_handoff_start__') != expected_stack or any(
                symbols[name] > expected_stack for name in ('_edata','_ebss')):
            raise ValueError('SRAM handoff overlaps initialized application storage')
    forbidden = ('amr_ota_boot_confirm','amr_ota_boot_run','HAL_FLASH_Program','HAL_FLASHEx_Erase','flash_operation')
    if not storage and not upload:
        forbidden += ('amr_ota_metadata_store','amr_ota_nor_program')
    if integration:
        if not offset or migration or storage or symbol_word('amr_ota_query_policy_marker')!=0x51525931 or symbol_word('amr_ota_integration_query_marker')!=0x51494E54:
            raise ValueError('Integration QUERY requires explicit normal-motion QUERY markers')
        forbidden += ('amr_ota_nor_erase','amr_ota_boot_stage')
    if upload:
        if (not offset or migration or storage or integration or
                symbol_word('amr_ota_upload_policy_marker')!=0x55504C44 or
                symbol_word('amr_ota_query_policy_marker')!=0 or
                any(name not in symbols for name in ('amr_ota_maintenance_board_tick',
                    'amr_ota_maintenance_board_begin','amr_ota_nor_program','amr_ota_nor_erase'))):
            raise ValueError('Upload requires explicit maintenance/candidate-only profile')
        forbidden += ('amr_ota_metadata_store','amr_ota_boot_stage')
    if storage and (not offset or not migration or symbol_word('amr_ota_storage_marker')!=0x53544F52 or
                    any(name not in symbols for name in ('amr_ota_storage_create','amr_ota_boot_stage','amr_ota_nor_program'))):
        raise ValueError('Storage adapter requires permanent readonly, explicit marker and retained adapter')
    if offset and ('amr_ota_app_early_init' not in symbols or 'amr_ota_app_observe' not in symbols
                   or any(name in symbols for name in forbidden)):
        raise ValueError('Trial application integration missing or runtime Flash-confirm path linked')
    flash_end = base
    for index in range(header[10]):
        program = struct.unpack_from('<8I', data, header[5] + index * header[9])
        kind, _, _, physical, file_size, *_ = program
        if kind == 1 and file_size:
            if not base <= physical < physical + file_size <= limit:
                raise ValueError('Loadable segment outside allowed application Flash')
            flash_end = max(flash_end, physical + file_size)
        if (offset or boot) and kind == 1 and 0x20000000 <= program[2] < 0x20020000:
            if program[2] + program[5] > expected_stack:
                raise ValueError('RAM LOAD memory overlaps retained handoff area')
    disassembly = subprocess.check_output(
        [str(objdump), '-d', '--disassemble=Reset_Handler', str(path)], text=True)
    if offset:
        if '<__wrap_SystemInit>' not in disassembly:
            raise ValueError('Reset_Handler does not call relocation wrapper')
        wrapper = subprocess.check_output(
            [str(objdump), '-d', '--disassemble=__wrap_SystemInit', str(path)], text=True)
        if not all(fragment in wrapper for fragment in ('08010000', 'e000ed00', 'dsb', 'isb', '<SystemInit>')):
            raise ValueError('VTOR relocation/barriers/vendor SystemInit missing')
    elif '<SystemInit>' not in disassembly:
        raise ValueError('Ordinary startup no longer calls vendor SystemInit')
    ram_bytes = 0
    if boot:
        ram = by_name['.ramfunc']
        start, end = symbols['__ramfunc_start__'], symbols['__ramfunc_end__']
        if not (0x20000000 <= start < end <= 0x20020000 and ram[3] == start
                and symbols['_sdata'] == start and symbols['_edata'] >= end
                and base <= symbols['_sidata'] < limit
                and start <= (symbols['flash_operation'] & ~1) < end):
            raise ValueError('Flash busy path/startup-copy symbols are not confined to SRAM')
        busy = subprocess.check_output([str(objdump), '-d', '--disassemble=flash_operation', str(path)], text=True)
        if re.search(r'\sblx?(?:\.w)?\s', busy):
            raise ValueError('RAM busy path must not call out to other functions')
        for target in re.findall(r'\sb(?:\.[nw])?\s+([0-9a-f]+)\s+<', busy):
            if not start <= int(target, 16) < end:
                raise ValueError('RAM busy path branches outside copied SRAM code')
        if not all(fragment in busy for fragment in ('40023c00', '40003000', '05fa0004')):
            raise ValueError('Flash, watchdog, or in-RAM reset path absent')
        branch = subprocess.check_output([str(objdump), '-d', '--disassemble=branch', str(path)], text=True)
        if not all(fragment in branch for fragment in ('MSP', 'CONTROL', 'BASEPRI', 'cpsie', 'bx')):
            raise ValueError('Stack/control/interrupt handoff is incomplete')
        for index in range(header[10]):
            program = struct.unpack_from('<8I', data, header[5] + index * header[9])
            if program[0] == 1 and (program[6] & 3) == 3:
                raise ValueError('Writable executable LOAD segment')
        ram_bytes = end - start
    return dict(result='PASS', mode='integration_upload_lab' if upload else 'integration_query' if integration else 'storage' if storage else 'bootloader' if boot else 'migration' if migration else 'offset' if offset else 'normal',
                vector_base=hex(base), initial_msp=hex(stack), reset_handler=hex(reset),
                flash_load_bytes=flash_end - base, flash_capacity=limit - base,
                system_init_wrapper=offset, migration_readonly=migration, unsigned_lab=unsigned_lab,
                ram_busy_bytes=ram_bytes, hardware_executed=False)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('elf', type=Path)
    parser.add_argument('--kind', choices=['normal', 'offset', 'migration', 'storage', 'integration', 'upload', 'bootloader'], required=True)
    parser.add_argument('--objdump', type=Path, required=True)
    args = parser.parse_args()
    try:
        result = check(args.elf, args.kind in ('offset','migration','storage','integration','upload'), args.objdump,
                       args.kind == 'bootloader', args.kind in ('migration','storage'),args.kind=='storage',args.kind=='integration',args.kind=='upload')
    except (OSError, ValueError, KeyError, IndexError, struct.error, subprocess.CalledProcessError) as error:
        parser.exit(1, f'ELF layout rejected: {error}\n')
    print(json.dumps(result, indent=2))


if __name__ == '__main__':
    main()
