"""Read-only node3 commissioning snapshot. Never halt/reset/write the MCU.

Requires matching ELF and HEX, running firmware, and the separate inhibited
audit build. All scalar values are observations; this tool grants no motion.
"""

# Resolve both the grouped repository layout and flat exported tool bundles.
from pathlib import Path as _AMR_ToolPath
import sys as _AMR_tool_sys
_AMR_TOOLS_DIR = _AMR_ToolPath(__file__).resolve().parent
if (_AMR_TOOLS_DIR.parent / '_tool_entry.py').is_file():
    _AMR_TOOLS_DIR = _AMR_TOOLS_DIR.parent
if str(_AMR_TOOLS_DIR) not in _AMR_tool_sys.path:
    _AMR_tool_sys.path.insert(0, str(_AMR_TOOLS_DIR))

import argparse, hashlib, json, time
from pathlib import Path

LABELS = ['vendor_id', 'product_code', 'revision', 'serial', 'brake_accessory',
          'brake_duty_raw', 'brake_delay_ms', 'quick_stop_mode',
          'profile_acceleration_raw', 'profile_deceleration_raw',
          'quick_stop_deceleration_raw', 'max_speed_raw', 'control_word',
          'status_word', 'input_polarity', 'output_polarity', 'output_simulation',
          'out5_function_candidate', 'actual_output_bits', 'digital_input_bits']

def structure(dtype):
    while dtype.tag != 'DW_TAG_structure_type':
        dtype = dtype.get_DIE_from_attribute('DW_AT_type')
    return dtype

def members(dtype):
    return {d.attributes['DW_AT_name'].value.decode():
            d.attributes['DW_AT_data_member_location'].value
            for d in dtype.iter_children() if d.tag == 'DW_TAG_member'}

def layout(elf_path, hex_path, *, symbol='s_lift_audit', labels=LABELS):
    from elftools.elf.elffile import ELFFile
    from intelhex import IntelHex
    planned = IntelHex(str(hex_path))
    with elf_path.open('rb') as source:
        elf = ELFFile(source)
        checked = 0
        loads = [s for s in elf.iter_segments() if s['p_type'] == 'PT_LOAD']
        # ELF load segments can contain alignment padding absent from HEX.
        # Compare actual allocated file-backed sections, including .data LMA.
        for section in elf.iter_sections():
            if not section['sh_flags'] & 2 or section['sh_type'] == 'SHT_NOBITS' or not section['sh_size']:
                continue
            segment = next(s for s in loads if s['p_offset'] <= section['sh_offset']
                           and section['sh_offset'] + section['sh_size'] <= s['p_offset'] + s['p_filesz'])
            addr = int(segment['p_paddr'] + section['sh_offset'] - segment['p_offset'])
            data = section.data()
            if 0x08000000 <= addr < 0x08080000:
                assert addr + len(data) <= 0x08080000, 'ELF flash range invalid'
                assert data == bytes(planned.tobinarray(start=addr, end=addr + len(data) - 1)), 'ELF/HEX mismatch'
                checked += len(data)
        assert checked > 0, 'ELF has no flash payload'
        dies = [d for cu in elf.get_dwarf_info().iter_CUs() for d in cu.iter_DIEs()]
        variable = next(d for d in dies if d.tag == 'DW_TAG_variable'
                        and d.attributes.get('DW_AT_name')
                        and d.attributes['DW_AT_name'].value == symbol.encode()
                        and 'DW_AT_location' in d.attributes)
        loc = variable.attributes['DW_AT_location'].value
        assert loc[0] == 3 and len(loc) == 5, 'Unsupported symbol location'
        dtype = structure(variable.get_DIE_from_attribute('DW_AT_type'))
        array = next(d for d in dtype.iter_children() if d.attributes.get('DW_AT_name')
                     and d.attributes['DW_AT_name'].value == b'samples')
        array_type = array.get_DIE_from_attribute('DW_AT_type')
        row_type = structure(array_type.get_DIE_from_attribute('DW_AT_type'))
        row_sizes = {}
        for member in row_type.iter_children():
            if member.tag != 'DW_TAG_member':
                continue
            member_type = member.get_DIE_from_attribute('DW_AT_type')
            while 'DW_AT_byte_size' not in member_type.attributes:
                member_type = member_type.get_DIE_from_attribute('DW_AT_type')
            row_sizes[member.attributes['DW_AT_name'].value.decode()] = member_type.attributes['DW_AT_byte_size'].value
        size = dtype.attributes['DW_AT_byte_size'].value
        stride = row_type.attributes['DW_AT_byte_size'].value
        offsets = members(dtype)
        assert (size - offsets['samples']) // stride == len(labels)
        address = int.from_bytes(bytes(loc[1:]), 'little')
        assert 0x20000000 <= address and address + size <= 0x20020000, 'Audit outside SRAM'
        return dict(address=address, bytes=size, row_bytes=stride,
                    offsets=offsets, row_offsets=members(row_type), row_sizes=row_sizes), planned

def decode(raw, description, labels=LABELS):
    offsets = description['offsets']; fields = description['row_offsets']
    def scalar(base, field, length, signed=False):
        start = base + fields[field]
        return int.from_bytes(raw[start:start + length], 'little', signed=signed)
    result = dict(generation=int.from_bytes(raw[offsets['generation']:offsets['generation'] + 4], 'little'),
                  enabled=bool(raw[offsets['enabled']]), complete=bool(raw[offsets['complete']]),
                  next=raw[offsets['next']], samples=[])
    for i, label in enumerate(labels):
        base = offsets['samples'] + i * description['row_bytes']
        entry = dict(label=label, index=scalar(base, 'index', 2))
        for name in ('subindex', 'expected_size', 'actual_size'):
            entry[name] = scalar(base, name, 1)
        for name in ('completed', 'valid'):
            entry[name] = bool(scalar(base, name, 1))
        for name in ('raw_value', 'abort', 'requested_at', 'received_at'):
            entry[name] = scalar(base, name, 4)
        entry['rc'] = scalar(base, 'rc', description['row_sizes']['rc'], True)
        result['samples'].append(entry)
    return result

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--elf', type=Path, required=True)
    parser.add_argument('--expected-hex', type=Path, required=True)
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--layout-only', action='store_true', help='Inspect ELF/HEX only; no probe access')
    args = parser.parse_args()
    description, planned = layout(args.elf, args.expected_hex)
    result = dict(elf_sha256=hashlib.sha256(args.elf.read_bytes()).hexdigest(),
                  hex_sha256=hashlib.sha256(args.expected_hex.read_bytes()).hexdigest(),
                  ready_for_motion=False)
    if args.layout_only:
        result['layout'] = description
    else:
        from swd_readonly import readonly_session
        with readonly_session() as session:
            target = session.target
            for start, end in planned.segments():
                assert 0x08000000 <= start < end <= 0x08080000
                assert bytes(target.read_memory_block8(start, end - start)) == bytes(
                    planned.tobinarray(start=start, end=end - 1)), 'Board HEX mismatch'
            result['firmware_matches'] = True
            deadline = time.monotonic() + 20
            while True:
                raw = bytes(target.read_memory_block8(description['address'], description['bytes']))
                snapshot = decode(raw, description)
                assert target.is_running(), 'Core no longer running'
                if snapshot['enabled'] and snapshot['complete']:
                    second = decode(bytes(target.read_memory_block8(description['address'], description['bytes'])), description)
                    if snapshot == second:
                        result['audit'] = snapshot
                        break
                if time.monotonic() >= deadline:
                    raise RuntimeError('Audit incomplete/disabled; no motion or reset performed')
                time.sleep(.25)
            assert snapshot['next'] == len(LABELS) and all(row['completed'] for row in snapshot['samples'])
            result['valid_count'] = sum(row['valid'] for row in snapshot['samples'])
            result['core_running'] = target.is_running()
            assert result['core_running'], 'Core stopped after observation'
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(result, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')
    print(json.dumps(result, ensure_ascii=False))

if __name__ == '__main__':
    main()
