"""Read-only inhibited-image holding observation; no halt/reset or RAM writes."""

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
import time
from pathlib import Path
from elftools.elf.elffile import ELFFile
from intelhex import IntelHex
from swd_readonly import readonly_session

def concrete(die):
    while die.tag in ('DW_TAG_typedef', 'DW_TAG_const_type', 'DW_TAG_volatile_type'):
        die = die.get_DIE_from_attribute('DW_AT_type')
    return die

def decode(dtype, raw):
    dtype = concrete(dtype)
    if dtype.tag == 'DW_TAG_structure_type':
        values = {}
        for child in dtype.iter_children():
            if child.tag != 'DW_TAG_member':
                continue
            name = child.attributes['DW_AT_name'].value.decode()
            offset = child.attributes['DW_AT_data_member_location'].value
            kind = concrete(child.get_DIE_from_attribute('DW_AT_type'))
            size = kind.attributes['DW_AT_byte_size'].value
            values[name] = decode(kind, raw[offset:offset+size])
        return values
    signed = dtype.attributes.get('DW_AT_encoding')
    return int.from_bytes(raw, 'little', signed=signed is not None and signed.value in (5, 6))

def stable_fields(value):
    """Sample timestamps advance every tick; state values must still agree."""
    if isinstance(value, dict):
        return {key: stable_fields(item) for key, item in value.items()
                if key not in ('stamp', 'sampled_at')}
    return value

def main():
    p = argparse.ArgumentParser()
    p.add_argument('--elf', required=True)
    p.add_argument('--out', required=True)
    p.add_argument('--samples', type=int, default=60)
    p.add_argument('--layout-only', action='store_true')
    p.add_argument('--commissioning', action='store_true', help='Require exclusive 0..5mm empty-load Action configuration')
    p.add_argument('--extended', action='store_true', help='Require exclusive 0..65mm extended commissioning configuration')
    p.add_argument('--height-map', action='store_true', help='Require measured-height profile, 0..65mm, 1mm/s, +/-10mm acceptance')
    p.add_argument('--limit-reference', action='store_true', help='Require 0/72mm limit reference profile, 10mm/s and 10mm overtravel guard')
    args = p.parse_args()
    if args.extended and not args.commissioning:
        p.error('--extended requires --commissioning')
    if args.height_map and not args.extended:
        p.error('--height-map requires --extended and --commissioning')
    if args.limit_reference and not args.height_map:
        p.error('--limit-reference requires --height-map, --extended and --commissioning')
    if args.samples < 1 or args.samples > 120:
        p.error('samples must be 1..120')
    elf_path = Path(args.elf)
    with elf_path.open('rb') as source:
        elf = ELFFile(source)
        variables = {}
        for cu in elf.get_dwarf_info().iter_CUs():
            if not cu.get_top_DIE().attributes['DW_AT_name'].value.replace(b'\\', b'/').endswith(b'/lift_runtime.c'):
                continue
            for die in cu.iter_DIEs():
                name = die.attributes.get('DW_AT_name')
                if die.tag != 'DW_TAG_variable' or name is None or name.value not in (b's_status', b's_config'):
                    continue
                loc = die.attributes.get('DW_AT_location')
                if loc is None:
                    continue
                assert loc.value[0] == 3 and len(loc.value) == 5
                dtype = concrete(die.get_DIE_from_attribute('DW_AT_type'))
                address = int.from_bytes(bytes(loc.value[1:]), 'little')
                size = dtype.attributes['DW_AT_byte_size'].value
                assert 0x20000000 <= address < address+size <= 0x20020000
                variables[name.value.decode()] = (address, size, dtype)
        assert set(variables) == {'s_status', 's_config'}
        result = {'layout': {k: {'address': v[0], 'size': v[1]} for k, v in variables.items()}, 'samples': []}
        if not args.layout_only:
            planned = IntelHex(str(elf_path.with_suffix('.hex')))
            with readonly_session() as session:
                target = session.target
                for start, end in planned.segments():
                    for chunk in range(start, end, 4096):
                        finish = min(chunk+4096, end)
                        assert bytes(target.read_memory_block8(chunk, finish-chunk)) == bytes(planned.tobinarray(start=chunk, end=finish-1)), 'HEX mismatch'
                address, size, dtype = variables['s_config']
                config = decode(dtype, bytes(target.read_memory_block8(address, size)))
                if args.commissioning:
                    assert config['holding_contract_validated'] and config['required_holding_kind'] == 1
                    assert config['action']['calibrated'] and config['scale']['measured']
                    expected_max, expected_speed = (65000,10000) if args.extended else (5000,500)
                    if args.height_map:
                        expected_speed=1000
                        assert config['action']['position_tolerance']==10000
                        assert 0x08000000 <= config['action']['height_map'] < 0x08100000
                    else:
                        assert config['action']['height_map']==0
                    if args.limit_reference:
                        expected_max,expected_speed=72000,10000
                        assert config['action']['limit_reference_enabled']
                        assert config['action']['overtravel_margin']==10000
                    assert config['action']['maximum'] == expected_max and config['action']['max_speed'] == expected_speed
                    assert config['action']['motion_guard_enabled'] and config['scale']['physical_units_per_rev'] == 5288
                else:
                    assert not config['holding_contract_validated'] and config['required_holding_kind'] == 0
                    assert not config['action']['calibrated'] and not config['scale']['measured']
                result['config'] = config
                address, size, dtype = variables['s_status']
                for _ in range(args.samples):
                    assert target.is_running()
                    for retry in range(20):
                        first = decode(dtype, bytes(target.read_memory_block8(address, size)))
                        state = decode(dtype, bytes(target.read_memory_block8(address, size)))
                        # Producer copies atomically; sample timestamps may advance
                        # between reads. Retain all state/interval/position fields.
                        if stable_fields(first) == stable_fields(state):
                            break
                    else:
                        raise RuntimeError('Runtime snapshot unstable')
                    assert bool(state['motion_configured']) == args.commissioning and state['drive_target'] == 0
                    assert bool(state['feedback']['holding_verified']) == args.commissioning
                    assert state['powered_hold']['observed'] and state['powered_hold']['inputs_valid']
                    delta = ((state['feedback']['sampled_at']-state['powered_hold']['stamp']+2**31) % 2**32)-2**31
                    assert abs(delta) < config['powered_hold']['feedback_ttl_us'], 'Read spans exceed feedback TTL'
                    assert state['powered_hold']['position_max']-state['powered_hold']['position_min'] <= config['powered_hold']['max_position_span_counts']
                    result['samples'].append(state)
                    # Preserve completed observations if a later read fails.
                    Path(args.out).write_text(json.dumps(result, ensure_ascii=False, indent=2)+'\n', encoding='utf-8')
                    time.sleep(1)
    Path(args.out).write_text(json.dumps(result, ensure_ascii=False, indent=2)+'\n', encoding='utf-8')
    print('PASS: layout' if args.layout_only else f'PASS: {len(result["samples"])} powered-hold observations; commissioning={args.commissioning}, output zero')

if __name__ == '__main__':
    main()
