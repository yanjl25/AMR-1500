#!/usr/bin/env python3
"""读取冻结的STM32停车时序；HEX身份校验后安全只读，不暂停、不重置或改RAM。"""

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
import struct
from pathlib import Path

FIELDS = ('magic version bytes state reason flags armed_at event_observed_at reference_at cmd_until '
          'cmd_stamp cmd_rx session motion_reason left_zero_at right_zero_at left_zero_count right_zero_count '
          'left_zero_seen_at right_zero_seen_at near_zero_started_at near_zero_confirmed_at '
          'left_feedback_at right_feedback_at left_mm_s right_mm_s samples invalid_feedback_samples '
          'ended_at incomplete_reason').split()


def delta(end,start):
    value=(end-start)&0xffffffff
    return value-(1<<32) if value&(1<<31) else value


def decode(blob):
    if len(blob)!=120:
        raise ValueError('停车记录必须为120字节')
    row=dict(zip(FIELDS,struct.unpack('<30I',blob)))
    if (row['magic'],row['version'],row['bytes'])!=(0x53544D52,1,120):
        raise ValueError('停车记录ABI不匹配')
    if row['state'] not in (3,4):
        raise ValueError('停车记录尚未冻结')
    if row['state']==3 and row['flags']&11!=11:
        raise ValueError('完整记录缺少双侧零目标或连续近零证据')
    for field in ('left_mm_s','right_mm_s'):
        row[field]=delta(row[field],0)
    reference=row['reference_at']
    timings=dict(event_observation_us=delta(row['event_observed_at'],reference))
    if row['flags']&1:
        timings['left_zero_admission_us']=delta(row['left_zero_at'],reference)
    if row['flags']&2:
        timings['right_zero_admission_us']=delta(row['right_zero_at'],reference)
    if row['state']==3:
        timings['near_zero_onset_observed_us']=delta(row['near_zero_started_at'],reference)
        timings['stable_zero_confirmed_us']=delta(row['near_zero_confirmed_at'],reference)
    exact=bool(row['flags']&4)
    coherent=all(value>=0 for value in timings.values()) if exact else None
    return dict(record=row,relative_us=timings,reference_exact_local=exact,coherent=coherent,
        complete=row['state']==3,
        limitation='提交时间为HAL邮箱接收，不是CAN总线ACK；近零是5ms任务/异步反馈观测，非精确机械停转。'
                   'ESTOP/掉线及多原因仅使用本地观察时刻，不能独立归因或当作触点时间。')


def main():
    from elftools.elf.elffile import ELFFile
    from intelhex import IntelHex
    from swd_readonly import readonly_session
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--elf',type=Path,required=True)
    parser.add_argument('--out',type=Path,required=True)
    parser.add_argument('--inspect',action='store_true')
    args=parser.parse_args()
    if args.out.exists() or args.out.with_suffix('.bin').exists():
        parser.error('不能覆盖既有证据')
    with args.elf.open('rb') as source:
        elf=ELFFile(source)
        symbol=next(s for s in elf.get_section_by_name('.symtab').iter_symbols() if s.name=='g_stop_timing')
        address,size=symbol['st_value'],symbol['st_size']
    if size!=120 or not 0x20000000<=address<address+size<=0x20020000:
        raise RuntimeError('ELF停车记录地址或大小异常')
    planned=IntelHex(str(args.elf.with_suffix('.hex')))
    with readonly_session() as session:
        for start,end in planned.segments():
            if not 0x08000000<=start<end<=0x08080000:
                raise RuntimeError('HEX范围异常')
            if bytes(session.target.read_memory_block8(start,end-start))!=bytes(planned.tobinarray(start=start,end=end-1)):
                raise RuntimeError('板上固件身份不一致，拒绝读取RAM')
        blob=bytes(session.target.read_memory_block8(address,size))
        if args.inspect:
            result=dict(state=struct.unpack_from('<I',blob,12)[0],address=address,note='未冻结时仅检查状态')
        else:
            second=bytes(session.target.read_memory_block8(address,size))
            if blob!=second:
                raise RuntimeError('记录读取期间变化，拒绝保存')
            result=decode(blob)
            result['address']=address
    args.out.parent.mkdir(parents=True,exist_ok=True)
    if not args.inspect:
        with args.out.with_suffix('.bin').open('xb') as out:
            out.write(blob)
    with args.out.open('x',encoding='utf-8') as out:
        json.dump(result,out,ensure_ascii=False,indent=2)
    print(json.dumps(result,ensure_ascii=False))


if __name__=='__main__':
    main()
