"""Incremental read-only SWD evidence for one externally controlled OTA attempt.

Never uploads, reconnects, halts, resets, writes target memory or clears faults.
Start BEFORE the separate upload tool. Default 420s covers the 300s connection
lease and tool failure window. --events watches that tool's local JSONL output.
RAM reads are individually timed, NOT an atomic frozen MCU snapshot. Reset
clears target traces; already fsynced PC records survive it.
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
import hashlib
import json
import os
from pathlib import Path
import time

REQUIRED = {('ota_tcp_board.c', 'worker'): 'worker',
            ('ota_tcp_board.c', 'storage'): 'storage',
            ('ota_maintenance_board.c', 'maintenance'): 'maintenance'}
WANTED = dict(REQUIRED)
WANTED.update({('ota_tcp_board.c', 'amr_ota_tcp_diagnostics'): 'tcp_diagnostics',
               ('ota_tcp_board.c', 'first_gate_rejection'): 'first_gate_rejection',
               ('ota_tcp_board.c', 'amr_ota_tcp_stack_free_bytes'): 'stack_free_bytes',
               ('ota_tcp_board.c', 'amr_ota_tcp_profile'): 'tcp_profile',
               ('ota_maintenance_board.c', 'first_fault'): 'first_fault',
               ('ota_maintenance_board.c', 'ota_hold'): 'ota_powered_hold',
               ('ota_maintenance_board.c', 'hold_window'): 'ota_hold_window',
               ('startup_board.c', 's_input'): 'supervisor_input',
               ('startup_supervisor.c', 's_status'): 'supervisor',
               ('ethernetif.c', 's_stats'): 'ethernet',
               ('watchdog_service.c', 's_slot'): 'watchdog_slots',
               ('watchdog_service.c', 's_unhealthy_count'): 'watchdog_unhealthy_count',
               ('watchdog_service.c', 's_first_late_record'): 'watchdog_first_late',
               ('watchdog_service.c', 's_diag_trace'): 'diag_phase_trace',
               ('freertos_hooks.c', 'g_amr_rtos_fault'): 'rtos_fault',
               ('stm32f4xx_it.c', 'g_amr_cpu_fault'): 'cpu_fault',
               ('hal_timebase.c', 's_milliseconds'): 'hal_ms',
               ('main.c', 's_reset_cause'): 'reset_cause'})


def layout(elf):
    from startup_read import memory_allowed, type_size
    found = {}
    for cu in elf.get_dwarf_info().iter_CUs():
        unit = cu.get_top_DIE().attributes['DW_AT_name'].value.decode().replace('\\', '/').split('/')[-1]
        for die in cu.iter_DIEs():
            name = die.attributes.get('DW_AT_name')
            loc = die.attributes.get('DW_AT_location')
            key = (unit, name.value.decode()) if name else None
            if die.tag != 'DW_TAG_variable' or key not in WANTED or not loc:
                continue
            if len(loc.value) != 5 or loc.value[0] != 3:
                continue
            address = int.from_bytes(bytes(loc.value[1:]), 'little')
            kind = die.get_DIE_from_attribute('DW_AT_type')
            if not memory_allowed(address, type_size(kind)):
                continue  # linker-GC DWARF entry, not live target memory
            label = WANTED[key]
            if label in found:
                raise ValueError('Ambiguous ELF variable: ' + label)
            found[label] = (address, kind)
    missing = set(REQUIRED.values()) - set(found)
    if missing:
        raise ValueError('Required ELF variables missing: ' + str(sorted(missing)))
    ticks = elf.get_section_by_name('.symtab').get_symbol_by_name('xTickCount')
    if not ticks or len(ticks) != 1 or not memory_allowed(ticks[0]['st_value'], 4):
        raise ValueError('Missing exact RTOS clock')
    return found, ticks[0]['st_value']


class EventTail:
    """Consume only complete JSONL records; producer may be mid-write."""
    def __init__(self, path):
        self.path, self.offset, self.pending = path, 0, b''

    def poll(self):
        if not self.path or not self.path.exists():
            return []
        with self.path.open('rb') as stream:
            if stream.seek(0, 2) < self.offset:
                raise ValueError('Upload event log was truncated/replaced')
            stream.seek(self.offset)
            data = stream.read(1024 * 1024 + 1)
        if len(data) > 1024 * 1024:
            raise ValueError('Upload event log exceeds bounded incremental read')
        self.offset += len(data)
        lines = (self.pending + data).split(b'\n')
        self.pending = lines.pop()
        if len(self.pending) > 1024 * 1024:
            raise ValueError('Unterminated upload event record too large')
        triggers = []
        for line in lines:
            if not line.strip():
                continue
            event = str(json.loads(line).get('event', ''))
            if event == 'command_failed' or event.startswith(('FAILED', 'PASS')):
                triggers.append('control_event:' + event)
        return triggers


def signals(row, previous):
    values = row['values']
    result = []
    if values.get('first_gate_rejection',{}).get('valid'):
        result.append('tcp_safety_gate_first_rejection')
    if values.get('watchdog_first_late',{}).get('valid'):
        result.append('watchdog_first_late_frozen')
    if row.get('running') is False:
        result.append('core_not_running_no_resume')
    if ((row.get('tick_after_ms',row['tick_ms'])-row['tick_ms']) & 0xffffffff) >= 0x80000000:
        result.append('clock_restarted_during_nonatomic_sample')
    maintenance = values.get('maintenance', {})
    if maintenance.get('first_fault', {}).get('valid'):
        result.append('maintenance_first_fault')
    worker = values.get('worker', {})
    finish = worker.get('download', {}).get('finish', {})
    reply = worker.get('protocol', {}).get('reply_trace', {})
    if finish.get('phase') == 4 and finish.get('result'):
        result.append('finish_returned_error')
    if reply.get('opcode') == 3 and reply.get('phase') == 4 and not reply.get('emitted'):
        result.append('finish_emit_failed')
    if values.get('tcp_diagnostics', {}).get('close_reason'):
        result.append('finish_connection_closed')
    if previous:
        old_values = previous['values']
        if values.get('watchdog_unhealthy_count',0) > old_values.get('watchdog_unhealthy_count',0):
            result.append('watchdog_unhealthy_count_increased')
        # Unsigned delta accepts normal uint32 wrap, detects backward restart.
        if ((row['tick_ms'] - previous['tick_ms']) & 0xffffffff) >= 0x80000000:
            result.append('clock_restarted_or_inconsistent_read')
        if values.get('reset_cause') != previous['values'].get('reset_cause'):
            result.append('reset_cause_changed')
    if values.get('rtos_fault',{}).get('kind'):
        result.append('rtos_fault_latched')
    if any(values.get('cpu_fault',{}).get(k,0) for k in ('cfsr','hfsr')):
        result.append('CPU_fault_latched')
    return result


def capture(reader, output, seconds=420, interval=1, events=None, tail_seconds=10,
            clock=time.monotonic, sleep=time.sleep, metadata=None):
    first_path = output.with_suffix('.first-event.json')
    if output.exists() or first_path.exists():
        raise ValueError('Refusing overwrite or automatic retry')
    output.parent.mkdir(parents=True, exist_ok=True)
    began = clock()
    tail = EventTail(events)
    previous, first_saved, terminal_at, count = None, False, None, 0
    with output.open('x', encoding='utf-8') as stream:
        def save(value):
            stream.write(json.dumps(value, ensure_ascii=False) + '\n')
            stream.flush()
            os.fsync(stream.fileno())
        def first(value):
            with first_path.open('x', encoding='utf-8') as f:
                json.dump(value, f, ensure_ascii=False, indent=2)
                f.write('\n'); f.flush(); os.fsync(f.fileno())
        save(dict(event='capture_started', metadata=metadata or {}, seconds=seconds,
                  interval=interval, atomic_snapshot=False))
        try:
            while clock() - began < seconds:
                control = tail.poll()
                row = reader()
                row.update(event='sample', elapsed_s=clock()-began,
                           utc=datetime.now(timezone.utc).isoformat())
                row['signals'] = control + signals(row, previous)
                save(row); count += 1
                if row['signals'] and not first_saved:
                    first(row); first_saved = True
                # A target fault may precede the client's timeout by 90s.
                # Keep recording until the external attempt ends, not merely
                # ten seconds after the first RAM symptom.
                if control and terminal_at is None:
                    terminal_at = clock()
                previous = row
                if row.get('running') is False:
                    break
                if terminal_at is not None and clock()-terminal_at >= tail_seconds:
                    break
                sleep(min(interval, max(0, seconds-(clock()-began))))
        except BaseException as error:
            row = dict(event='capture_error_no_reconnect', error=str(error),
                       elapsed_s=clock()-began, samples=count)
            save(row)
            if not first_saved:
                first(row)
                first_saved = True
            raise
        finally:
            save(dict(event='capture_ended', samples=count, elapsed_s=clock()-began,
                      triggered=first_saved,control_terminal_observed=terminal_at is not None))
    return count


def main():
    from elftools.elf.elffile import ELFFile
    from intelhex import IntelHex
    from startup_read import decode, type_size
    from swd_readonly import readonly_session
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--elf', type=Path, required=True)
    p.add_argument('--expected-hex', type=Path, required=True)
    p.add_argument('--out', type=Path, required=True)
    p.add_argument('--events', type=Path, help='Local JSONL from the separate upload tool')
    p.add_argument('--seconds', type=float, default=420)
    p.add_argument('--interval', type=float, default=1)
    p.add_argument('--tail-seconds', type=float, default=10)
    p.add_argument('--layout-only', action='store_true')
    args = p.parse_args()
    if not 10 <= args.seconds <= 900 or not .2 <= args.interval <= 5 or not 0 <= args.tail_seconds <= 60:
        p.error('seconds10..900, interval0.2..5, tail-seconds0..60')
    if args.out.exists() or args.out.with_suffix('.first-event.json').exists():
        p.error('Output already exists; no overwrite/retry')
    if args.events and args.events.resolve() in (args.out.resolve(), args.out.with_suffix('.first-event.json').resolve()):
        p.error('Input events and output must differ')
    if args.events and args.events.exists() and args.events.stat().st_size:
        p.error('Start before upload with a new or empty event log; refuse stale events')
    with args.elf.open('rb') as f:
        found, tick = layout(ELFFile(f))
        planned = IntelHex(str(args.expected_hex))
        segments = planned.segments()
        if not segments or any(not 0x08000000 <= a < b <= 0x08080000 for a,b in segments):
            p.error('Expected HEX outside supported OTA internal range')
        info = dict(elf_sha256=hashlib.sha256(args.elf.read_bytes()).hexdigest(),
                    reader_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
                    hex_sha256=hashlib.sha256(args.expected_hex.read_bytes()).hexdigest(),
                    variables={k:dict(address=hex(at),bytes=type_size(kind)) for k,(at,kind) in found.items()})
        if args.layout_only:
            print(json.dumps(info, ensure_ascii=False)); return
        with readonly_session() as session:
            t = session.target
            for a,b in segments:
                if bytes(t.read_memory_block8(a,b-a)) != bytes(planned.tobinarray(start=a,end=b-1)):
                    raise ValueError('Exact target HEX mismatch; no capture/retry')
            info['firmware_matches'] = True
            last_tick = [None]
            def read():
                before = t.read32(tick)
                if last_tick[0] is not None and ((before-last_tick[0]) & 0xffffffff) >= 0x80000000:
                    # Do not decode an arbitrary replacement image's RAM with
                    # the previous ELF after a restart. No reconnect/reset.
                    for a,b in segments:
                        if bytes(t.read_memory_block8(a,b-a)) != bytes(planned.tobinarray(start=a,end=b-1)):
                            raise ValueError('Target image changed after clock restart')
                last_tick[0] = before
                values = {k:decode(kind,bytes(t.read_memory_block8(at,type_size(kind)))) for k,(at,kind) in found.items()}
                return dict(tick_ms=before,tick_after_ms=t.read32(tick),values=values,
                            running=t.is_running(),gpio_clock_enabled=bool(t.read32(0x40023830)&64),
                            estop_input_bit=bool(t.read32(0x40021810)&128))
            print(json.dumps(dict(event='identity_verified_capture_starting',out=str(args.out))),flush=True)
            count = capture(read,args.out,args.seconds,args.interval,args.events,args.tail_seconds,metadata=info)
    print(json.dumps(dict(samples=count,out=str(args.out),target_writes=False)))


if __name__ == '__main__':
    main()
