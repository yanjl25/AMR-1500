"""专用SOC试验固件邮箱控制；仅写请求序号、SOC上限、租期。

仅允许5.0%、5.1%、撤销注入。不会写安全锁存、GPIO、驱动器或有效位。
邮箱仅存在于AMR_ENABLE_SOC_BENCH构建；保持真实BMS通信与采样时效。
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
from pathlib import Path
import time
from elftools.elf.elffile import ELFFile
from intelhex import IntelHex
from pyocd.core.helpers import ConnectHelper
from startup_read import capture, concrete, decode, type_size, memory_allowed
from swd_readonly import probe_exclusive, READONLY_OPTIONS


def main():
    p = argparse.ArgumentParser(description=__doc__)
    for name in ['elf','expected-hex','out']:
        p.add_argument('--'+name,type=Path,required=True)
    p.add_argument('--cap',type=int,choices=[50,51,1000],required=True)
    args = p.parse_args()
    if args.out.exists():
        p.error('Refusing to overwrite existing request evidence')
    before = capture(args.elf,args.expected_hex)
    row = before['samples'][0]
    assert row['config']['in03_enabled'] and not row['rotate_config']['auto_home']
    assert row['snapshot']['velocity']['left'] == row['snapshot']['velocity']['right'] == 0
    bms = row['snapshot']['bms']
    assert bms['online'] and bms['data_valid'] and not bms['charging'] and bms['pack_ma'] >= 0
    for axis in ['lift','rotate']:
        assert row[axis]['drive_target'] == row[axis]['feedback']['velocity'] == 0
        assert row[axis]['feedback']['stopped_confirmed'] and row[axis]['feedback']['holding_verified']
        assert row[axis]['action']['action_id'] == 0
    variables = {}
    with args.elf.open('rb') as stream:
        elf = ELFFile(stream)
        for cu in elf.get_dwarf_info().iter_CUs():
            unit = cu.get_top_DIE().attributes['DW_AT_name'].value.replace(b'\\',b'/')
            if not unit.endswith(b'/bms_task.c'):
                continue
            for die in cu.iter_DIEs():
                name,loc = die.attributes.get('DW_AT_name'),die.attributes.get('DW_AT_location')
                if die.tag != 'DW_TAG_variable' or not name or not loc:
                    continue
                if name.value not in [b's_soc_bench_request',b's_soc_bench_status']:
                    continue
                assert loc.value[0] == 3 and len(loc.value) == 5
                address = int.from_bytes(bytes(loc.value[1:]),'little')
                kind = concrete(die.get_DIE_from_attribute('DW_AT_type'))
                assert memory_allowed(address,type_size(kind)) and 0x20000000 <= address < 0x20020000
                variables[name.value.decode()] = (address,kind)
        assert len(variables) == 2, 'Not a dedicated SOC bench image'
        request, request_kind = variables['s_soc_bench_request']
        status, status_kind = variables['s_soc_bench_status']
        fields = {c.attributes['DW_AT_name'].value.decode():c.attributes['DW_AT_data_member_location'].value
                  for c in request_kind.iter_children() if c.tag == 'DW_TAG_member'}
        assert fields == {'seq':0,'cap_permille':4,'lease_ms':8} and type_size(request_kind) == 12
        result = {'before':before,'cap_permille':args.cap,'lease_ms':600000,
                  'tool_sha256':hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),'passed':False}
        args.out.parent.mkdir(parents=True,exist_ok=True)
        with args.out.open('x',encoding='utf-8') as evidence:
            try:
                with probe_exclusive('48FE52963630'):
                    session = ConnectHelper.session_with_chosen_probe(blocking=False, unique_id='48FE52963630',
                        target_override='stm32f407zetx',options=dict(READONLY_OPTIONS))
                    assert session is not None
                    with session:
                        target = session.target
                        assert target.is_running()
                        planned = IntelHex(str(args.expected_hex))
                        for start,end in planned.segments():
                            assert bytes(target.read_memory_block8(start,end-start)) == bytes(planned.tobinarray(start=start,end=end-1))
                        previous = decode(status_kind,bytes(target.read_memory_block8(status,type_size(status_kind))))
                        seq = (max(target.read32(request),previous['applied_seq'],previous['rejected_seq'])+1)&0xffffffff
                        if seq == 0:
                            seq = 1
                        result['seq'] = seq
                        # Commit last. DevicePollTask ignores seq=0 while fields change.
                        target.write32(request,0)
                        target.write32(request+4,args.cap)
                        target.write32(request+8,600000)
                        target.write32(request,seq)
                        deadline = time.monotonic()+4
                        while True:
                            observed = decode(status_kind,bytes(target.read_memory_block8(status,type_size(status_kind))))
                            result['observed'] = observed
                            if observed['applied_seq'] == seq:
                                break
                            assert time.monotonic() < deadline, 'Mailbox not applied'
                            time.sleep(.1)
                        assert observed['real_soc'] <= 1000
                        assert observed['effective_soc'] == min(observed['real_soc'],args.cap)
                        assert target.is_running()
                        result['passed'] = True
            except Exception as exc:
                result['error'] = str(exc)
                raise
            finally:
                evidence.write(json.dumps(result,ensure_ascii=False,indent=2)+'\n')
    print(json.dumps({k:result[k] for k in ['passed','seq','cap_permille','observed']},ensure_ascii=False))


if __name__ == '__main__':
    main()
