"""IN03运行中SWD边沿诊断；只读，不halt/reset、不写RAM、不发命令。

20ms轮询不是逻辑分析仪；可观察50ms监督消抖以上的状态变化，
不能据此排除两个采样之间的电气毛刺。各变量为顺序读取，非原子快照。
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
from datetime import datetime, timezone
import json
from pathlib import Path
import time
from elftools.elf.elffile import ELFFile
from startup_read import capture, concrete, decode, type_size, memory_allowed
from swd_readonly import readonly_session


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ['elf', 'expected-hex', 'out']:
        parser.add_argument('--'+name, type=Path, required=True)
    parser.add_argument('--seconds', type=int, default=300)
    args = parser.parse_args()
    if args.out.exists() or not 1 <= args.seconds <= 600:
        parser.error('Use new output file and duration 1..600 seconds')
    baseline = capture(args.elf, args.expected_hex)
    initial = baseline['samples'][0]
    assert initial['config']['readonly'] and initial['config']['in03_enabled']
    assert initial['supervisor']['decision']['permits'] == 0
    variables = {}
    wanted = {('startup_supervisor.c', 's_core'): 'core',
              ('startup_supervisor.c', 's_status'): 'status',
              ('safety_channel.c', 's_flt'): 'filter'}
    with args.elf.open('rb') as stream:
        elf = ELFFile(stream)
        ticks = elf.get_section_by_name('.symtab').get_symbol_by_name('xTickCount')[0]['st_value']
        for cu in elf.get_dwarf_info().iter_CUs():
            unit = cu.get_top_DIE().attributes['DW_AT_name'].value.replace(b'\\', b'/').decode().rsplit('/',1)[-1]
            for die in cu.iter_DIEs():
                name, location = die.attributes.get('DW_AT_name'), die.attributes.get('DW_AT_location')
                if die.tag != 'DW_TAG_variable' or not name or not location:
                    continue
                label = wanted.get((unit, name.value.decode()))
                if label is None:
                    continue
                assert location.value[0] == 3 and len(location.value) == 5
                address = int.from_bytes(bytes(location.value[1:]), 'little')
                kind = concrete(die.get_DIE_from_attribute('DW_AT_type'))
                assert memory_allowed(address, type_size(kind))
                variables[label] = (address, kind)
        assert len(variables) == 3 and memory_allowed(ticks, 4)
        args.out.parent.mkdir(parents=True, exist_ok=True)
        with args.out.open('x', encoding='utf-8', buffering=1) as log, readonly_session() as session:
            log.write(json.dumps({'type':'baseline', 'data':baseline}, ensure_ascii=False)+'\n')
            print('IN03 edge recording ready; readonly, no commands.', flush=True)
            started = previous = time.monotonic()
            last = None
            samples = 0
            while time.monotonic()-started < args.seconds:
                now = time.monotonic()
                values = {label:decode(kind, bytes(session.target.read_memory_block8(address,type_size(kind))))
                          for label,(address,kind) in variables.items()}
                status, core, flt = values['status'], values['core'], values['filter'][3]
                record = {'board_tick_ms':session.target.read32(ticks),
                    'button':core['button'], 'in03_filter':flt,
                    'pending':core['pending'], 'manual_required':core['manual_required'],
                    'accepted':status['reset_accepted'], 'rejected':status['reset_rejected'],
                    'last_result':status['last_reset_result'], 'last_blocks':status['last_reset_blocks'],
                    'recovery_epoch':status['recovery_epoch'], 'permits':status['decision']['permits']}
                comparable = {k:v for k,v in record.items() if k != 'board_tick_ms'}
                # Filter's counter/window run continuously; changes of interest
                # are the input, debounced state, forcing and reset outcome.
                comparable['in03_filter'] = {k:flt[k] for k in ['stable','cand','last_raw','forced']}
                samples += 1
                if comparable != last or now-previous >= 1:
                    log.write(json.dumps({'type':'sample', 'utc':datetime.now(timezone.utc).isoformat(),
                        'elapsed_s':round(now-started,6), 'data':record}, ensure_ascii=False)+'\n')
                    previous = now
                    last = comparable
                assert record['permits'] == 0, 'Readonly gate lost'
                assert session.target.is_running()
                time.sleep(0.02)
            log.write(json.dumps({'type':'complete', 'polls':samples, 'seconds':time.monotonic()-started})+'\n')
            print('Recording complete: '+str(args.out), flush=True)


if __name__ == '__main__':
    main()
