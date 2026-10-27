"""Inspect built ARM ELF layout and early vector relocation; never flashes it."""
import argparse
import json
import struct
import subprocess
from pathlib import Path


def check(path, offset, objdump):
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
    vector = by_name['.isr_vector']
    base = 0x08010000 if offset else 0x08000000
    if vector[3] != base or vector[5] < 0x188:
        raise ValueError('Incorrect vector address/size')
    stack, reset = struct.unpack_from('<II', data, vector[4])
    if stack != 0x20020000 or not reset & 1:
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
    flash_end = base
    for index in range(header[10]):
        program = struct.unpack_from('<8I', data, header[5] + index * header[9])
        kind, _, _, physical, file_size, *_ = program
        if kind == 1 and file_size:
            if not base <= physical < physical + file_size <= 0x08080000:
                raise ValueError('Loadable segment outside allowed application Flash')
            flash_end = max(flash_end, physical + file_size)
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
    return dict(result='PASS', mode='offset' if offset else 'normal',
                vector_base=hex(base), initial_msp=hex(stack), reset_handler=hex(reset),
                flash_load_bytes=flash_end - base, flash_capacity=0x08080000 - base,
                system_init_wrapper=offset, hardware_executed=False)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('elf', type=Path)
    parser.add_argument('--kind', choices=['normal', 'offset'], required=True)
    parser.add_argument('--objdump', type=Path, required=True)
    args = parser.parse_args()
    try:
        result = check(args.elf, args.kind == 'offset', args.objdump)
    except (OSError, ValueError, KeyError, IndexError, struct.error, subprocess.CalledProcessError) as error:
        parser.exit(1, f'ELF layout rejected: {error}\n')
    print(json.dumps(result, indent=2))


if __name__ == '__main__':
    main()
