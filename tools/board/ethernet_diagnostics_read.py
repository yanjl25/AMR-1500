"""运行中只读采集ETH DMA、LwIP接收池和Agent计数；完整HEX校验，不halt/reset/写RAM。"""

# Resolve both the grouped repository layout and flat exported tool bundles.
from pathlib import Path as _AMR_ToolPath
import sys as _AMR_tool_sys
_AMR_TOOLS_DIR = _AMR_ToolPath(__file__).resolve().parent
if (_AMR_TOOLS_DIR.parent / '_tool_entry.py').is_file():
    _AMR_TOOLS_DIR = _AMR_TOOLS_DIR.parent
if str(_AMR_TOOLS_DIR) not in _AMR_tool_sys.path:
    _AMR_tool_sys.path.insert(0, str(_AMR_TOOLS_DIR))

import argparse
from datetime import datetime, timezone
import hashlib
import json
from pathlib import Path
import time

from elftools.elf.elffile import ELFFile
from intelhex import IntelHex
from lift_powered_hold_read import concrete
import startup_read as sr
from swd_readonly import readonly_session


def capture(elf_path, hex_path, rounds, interval):
    planned = IntelHex(str(hex_path))
    with elf_path.open('rb') as stream:
        elf = ELFFile(stream)
        symbols = elf.get_section_by_name('.symtab')
        symbol = symbols.get_symbol_by_name('lwip_stats')[0]
        address, size = int(symbol['st_value']), int(symbol['st_size'])
        variables, stats, pool = {}, None, None
        for cu in elf.get_dwarf_info().iter_CUs():
            unit = cu.get_top_DIE().attributes['DW_AT_name'].value.decode().replace('\\', '/').split('/')[-1]
            for die in cu.iter_DIEs():
                name = die.attributes.get('DW_AT_name')
                if not name:
                    continue
                if die.tag == 'DW_TAG_structure_type' and 'DW_AT_byte_size' in die.attributes:
                    if name.value == b'stats_' and sr.type_size(die) == size:
                        stats = die
                    if name.value == b'stats_mem':
                        pool = die
                label = {('ethernetif.c', 's_stats'): 'ethernet',
                         ('microros_task.c', 's_agent_monitor'): 'agent'}.get((unit, name.value.decode()))
                loc = die.attributes.get('DW_AT_location')
                if label and die.tag == 'DW_TAG_variable' and loc:
                    assert loc.value[0] == 3 and len(loc.value) == 5
                    variables[label] = (int.from_bytes(bytes(loc.value[1:]), 'little'),
                                        concrete(die.get_DIE_from_attribute('DW_AT_type')))
        assert stats is not None and pool is not None and set(variables) == {'ethernet', 'agent'}
        variables['lwip'] = address, stats
        result = {'hex_sha256': hashlib.sha256(hex_path.read_bytes()).hexdigest(),
                  'samples': [], 'layout': {k: {'address': a, 'size': sr.type_size(t)}
                                            for k, (a, t) in variables.items()}}
        with readonly_session() as session:
            target = session.target
            assert target.is_running()
            for start, end in planned.segments():
                assert 0x08000000 <= start < end <= 0x08080000
                assert bytes(target.read_memory_block8(start, end-start)) == bytes(
                    planned.tobinarray(start=start, end=end-1)), 'Board HEX mismatch'
            result['firmware_matches'] = True
            for n in range(rounds):
                row = {'utc': datetime.now(timezone.utc).isoformat()}
                for name, (a, t) in variables.items():
                    assert sr.memory_allowed(a, sr.type_size(t))
                    row[name] = sr.decode(t, bytes(target.read_memory_block8(a, sr.type_size(t))))
                pools = []
                for a in row['lwip']['memp']:
                    assert sr.memory_allowed(a, sr.type_size(pool))
                    pools.append(sr.decode(pool, bytes(target.read_memory_block8(a, sr.type_size(pool)))))
                row['lwip']['pool_stats'] = pools
                assert target.is_running()
                result['samples'].append(row)
                if n + 1 < rounds:
                    time.sleep(interval)
        return result


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--elf', type=Path, required=True)
    p.add_argument('--expected-hex', type=Path, required=True)
    p.add_argument('--out', type=Path, required=True)
    p.add_argument('--rounds', type=int, default=12)
    p.add_argument('--interval', type=float, default=5)
    a = p.parse_args()
    if a.out.exists() or not 1 <= a.rounds <= 120 or not 0 <= a.interval <= 5:
        p.error('输出不得存在；rounds=1..120，interval=0..5秒')
    r = capture(a.elf, a.expected_hex, a.rounds, a.interval)
    a.out.parent.mkdir(parents=True, exist_ok=True)
    a.out.write_text(json.dumps(r, ensure_ascii=False, indent=2)+'\n', encoding='utf-8')
    print(json.dumps({'firmware_matches': True, 'samples': len(r['samples']), 'out': str(a.out)}))


if __name__ == '__main__':
    main()
