"""启动监督运行中SWD只读记录。校验完整HEX；不halt/reset/写RAM或GPIO。"""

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
from swd_readonly import readonly_session

WANTED = {
    ("startup_supervisor.c", "s_status"): "supervisor",
    ("startup_supervisor.c", "s_config"): "config",
    ("startup_supervisor.c", "s_core"): "core",
    ("startup_board.c", "s_input"): "input",
    ("startup_gate.c", "s_gate"): "gate",
    ("host_link.c", "s_stats"): "host_link",
    ("state_snapshot.c", "s_state"): "snapshot",
    ("lift_runtime.c", "s_status"): "lift",
    ("rotate_runtime.c", "s_status"): "rotate",
    ("motion_control.c", "s_status"): "motion",
    ("safety_supervisor.c", "s_latched"): "safety_latches",
    ("safety_supervisor.c", "s_fault_generation"): "fault_generation",
    ("tasks.c", "amr_rotate_config"): "rotate_config",
    ("tasks.c", "amr_lift_config"): "lift_config",
}
OPTIONAL_WANTED = {
    ('ota_maintenance_board.c', 'first_fault'): 'first_ota_fault',
    ('ota_maintenance_board.c', 'maintenance'): 'ota_maintenance',
    ('ota_tcp_board.c', 'storage'): 'ota_storage',
    ('ota_tcp_board.c', 'amr_ota_tcp_profile'): 'ota_tcp_profile',
    ('mechanism_topics.c', 's_first_fault'): 'first_mechanism_fault',
    ('bms_task.c', 's_status'): 'bms_client_status',
    ('microros_task.c', 's_agent_monitor'): 'agent_monitor',
    ('bms_task.c', 's_soc_bench_request'): 'soc_bench_request',
    ('bms_task.c', 's_soc_bench_status'): 'soc_bench_status',
}

def array_count(kind):
    count=1
    for child in kind.iter_children():
        if child.tag!='DW_TAG_subrange_type':continue
        if 'DW_AT_count' in child.attributes:
            count*=child.attributes['DW_AT_count'].value
        else:
            lower=child.attributes.get('DW_AT_lower_bound')
            count*=child.attributes['DW_AT_upper_bound'].value-(lower.value if lower else 0)+1
    return count

def type_size(kind):
    kind=concrete(kind)
    if kind.tag=='DW_TAG_array_type':
        return array_count(kind)*type_size(kind.get_DIE_from_attribute('DW_AT_type'))
    return kind.attributes['DW_AT_byte_size'].value

def decode(kind,raw):
    kind=concrete(kind)
    if kind.tag=='DW_TAG_structure_type':
        values={}
        for child in kind.iter_children():
            if child.tag!='DW_TAG_member':continue
            member=child.get_DIE_from_attribute('DW_AT_type')
            offset=child.attributes['DW_AT_data_member_location'].value
            values[child.attributes['DW_AT_name'].value.decode()]=decode(member,raw[offset:offset+type_size(member)])
        return values
    if kind.tag=='DW_TAG_array_type':
        member=kind.get_DIE_from_attribute('DW_AT_type');size=type_size(member)
        return [decode(member,raw[n*size:(n+1)*size]) for n in range(array_count(kind))]
    signed=kind.attributes.get('DW_AT_encoding')
    return int.from_bytes(raw,'little',signed=signed is not None and signed.value in (5,6))

def memory_allowed(address, size):
    return any(lo <= address < address + size <= hi for lo, hi in (
        (0x20000000, 0x20020000), (0x10000000, 0x10010000),
        (0x08000000, 0x08080000)))

def elapsed(now, stamp):
    return (now - stamp) & 0xffffffff

def check_readonly(row, held):
    s, snapshot = row["supervisor"], row["snapshot"]
    assert s["enabled"] and s["readonly"] and not s["in03_enabled"]
    assert s["have_sample"] and s["decision"]["permits"] == 0
    assert s["decision"]["stop_request"] and not s["reset_accepted"]
    assert elapsed(row["observed_us"]["supervisor"], s["stamp"]) < 30000
    assert row["config"]["readonly"] and row["config"]["require_manual_boot"]
    assert not row["rotate_config"]["auto_home"]
    assert snapshot["fsm_valid"]
    safety = snapshot["safety"]
    assert safety["sampled"] and safety["io_valid"] and safety["estop"]
    assert bool(safety["di_bits"] & 0x80) == held
    assert not safety["bumper_front"] and not safety["bumper_rear"]
    assert elapsed(row["observed_us"]["snapshot"], safety["stamp"]) < 100000
    velocity = snapshot["velocity"]
    assert velocity["sampled"] and velocity["converted"]
    assert velocity["left"] == velocity["right"] == 0
    for stamp in (velocity["left_stamp"], velocity["right_stamp"]):
        assert elapsed(row["observed_us"]["snapshot"], stamp) < 150000
    bms = snapshot["bms"]
    assert bms["online"] and bms["data_valid"] and not bms["charging"] and bms["pack_ma"] >= 0
    assert elapsed(row["observed_us"]["snapshot"], bms["sample_stamp"]) < bms["sample_ttl"]
    for name in ("lift", "rotate"):
        axis = row[name]
        assert axis["drive_target"] == axis["feedback"]["velocity"] == 0
        assert axis["feedback"]["stopped_confirmed"] and axis["feedback"]["holding_verified"]
        assert axis["feedback"]["position_valid"] and not axis["output_fault"]
        assert not axis["action"]["homed"] and not axis["action"]["action_id"]
        assert elapsed(row["observed_us"][name], axis["feedback"]["sampled_at"]) < 100000
    assert not row["rotate"]["auto_home_started"]
    if row.get("stack_report"):
        for item in row["stack_report"].split():
            label, values = item.split("=")
            remaining, capacity = map(int, values.split("/"))
            assert 0 < remaining <= capacity, label

def capture(elf_path, hex_path, rounds=1, interval=1, layout_only=False, expect=None):
    planned = IntelHex(str(hex_path))
    with Path(elf_path).open("rb") as stream:
        elf = ELFFile(stream)
        loads = [s for s in elf.iter_segments() if s["p_type"] == "PT_LOAD"]
        for section in elf.iter_sections():
            if not section["sh_flags"] & 2 or section["sh_type"] == "SHT_NOBITS" or not section["sh_size"]:
                continue
            seg = next(s for s in loads if s["p_offset"] <= section["sh_offset"] and
                       section["sh_offset"] + section["sh_size"] <= s["p_offset"] + s["p_filesz"])
            address = int(seg["p_paddr"] + section["sh_offset"] - seg["p_offset"])
            if 0x08000000 <= address < 0x08080000:
                assert section.data() == bytes(planned.tobinarray(start=address, end=address+section["sh_size"]-1)), "ELF/HEX mismatch"
        variables, stack = {}, None
        for cu in elf.get_dwarf_info().iter_CUs():
            unit = cu.get_top_DIE().attributes["DW_AT_name"].value.replace(b"\\", b"/").decode().rsplit("/", 1)[-1]
            for die in cu.iter_DIEs():
                name, loc = die.attributes.get("DW_AT_name"), die.attributes.get("DW_AT_location")
                if die.tag == "DW_TAG_subprogram" and name and name.value == b"amr_tasks_stack_report":
                    for child in die.iter_children():
                        attr = child.attributes.get("DW_AT_name")
                        place = child.attributes.get("DW_AT_location")
                        if attr and attr.value == b"buf" and place and place.value[0] == 3:
                            stack = int.from_bytes(bytes(place.value[1:]), "little")
                if die.tag != "DW_TAG_variable" or not name or not loc:
                    continue
                key = (unit, name.value.decode())
                label = WANTED.get(key, OPTIONAL_WANTED.get(key))
                if label is None:
                    continue
                assert loc.value[0] == 3 and len(loc.value) == 5
                kind = concrete(die.get_DIE_from_attribute("DW_AT_type"))
                address = int.from_bytes(bytes(loc.value[1:]), "little")
                assert memory_allowed(address, kind.attributes["DW_AT_byte_size"].value)
                assert label not in variables
                variables[label] = address, kind
        assert set(WANTED.values()) <= set(variables), set(WANTED.values()) - set(variables)
        ticks = elf.get_section_by_name(".symtab").get_symbol_by_name("xTickCount")
        assert ticks and len(ticks) == 1 and ticks[0]["st_size"] == 4
        tick_address = int(ticks[0]["st_value"])
        assert memory_allowed(tick_address, 4)
        result = {"hex_sha256": hashlib.sha256(Path(hex_path).read_bytes()).hexdigest(),
                  "reader_sha256": hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
                  "layout": {name: {"address": address, "size": kind.attributes["DW_AT_byte_size"].value}
                             for name, (address, kind) in variables.items()}, "samples": []}
        # A disabled text-report function can leave a DWARF-only static buffer
        # at address zero after linker GC. It is optional, not live RAM.
        stack_available = stack is not None and memory_allowed(stack, 256)
        result["stack_report_available"] = stack_available
        if layout_only:
            for _,kind in variables.values():
                decode(kind,bytes(type_size(kind)))
            return result
        with readonly_session() as session:
            target = session.target
            for start, end in planned.segments():
                assert 0x08000000 <= start < end <= 0x08080000
                assert bytes(target.read_memory_block8(start, end-start)) == bytes(planned.tobinarray(start=start, end=end-1)), "Board HEX mismatch"
            result["firmware_matches"] = True
            for n in range(rounds):
                row = {"utc": datetime.now(timezone.utc).isoformat(), "observed_us": {}}
                for name, (address, kind) in variables.items():
                    row[name] = decode(kind, bytes(target.read_memory_block8(address, kind.attributes["DW_AT_byte_size"].value)))
                    row["observed_us"][name] = (target.read32(tick_address) * 1000) & 0xffffffff
                if stack_available:
                    row["stack_report"] = bytes(target.read_memory_block8(stack, 256)).split(b"\0")[0].decode()
                row["running"] = target.is_running()
                assert row["running"]
                result["samples"].append(row)
                # Record failed observations before reporting a failed assertion.
                if expect:
                    try:
                        check_readonly(row, expect == "held")
                        row["passed"] = True
                    except AssertionError as exc:
                        row["passed"] = False
                        row["error"] = str(exc) or "readonly check failed"
                if n + 1 < rounds:
                    time.sleep(interval)
        return result

def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--elf", type=Path, required=True)
    p.add_argument("--expected-hex", type=Path, required=True)
    p.add_argument("--out", type=Path, required=True)
    p.add_argument("--rounds", type=int, default=1)
    p.add_argument("--interval", type=float, default=1)
    p.add_argument("--layout-only", action="store_true")
    p.add_argument("--expect", choices=["held", "released"])
    args = p.parse_args()
    if not 1 <= args.rounds <= 70 or not 0 <= args.interval <= 5:
        p.error("rounds 1..70, interval 0..5 seconds")
    if args.out.exists():
        p.error("Refusing to overwrite an existing capture")
    result = capture(args.elf, args.expected_hex, args.rounds, args.interval, args.layout_only, args.expect)
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(result, ensure_ascii=False, indent=2)+"\n", encoding="utf-8")
    failed = any(not sample.get("passed", True) for sample in result["samples"])
    print(json.dumps({"layout_only": args.layout_only, "samples": len(result["samples"]), "passed": not failed, "out": str(args.out)}, ensure_ascii=False))
    return int(failed)

if __name__ == "__main__":
    raise SystemExit(main())
