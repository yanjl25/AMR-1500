"""专用断档诊断只读导出。匹配HEX，保持运行，不复位、不写控制状态。"""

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
import struct
from pathlib import Path
from elftools.elf.elffile import ELFFile
from intelhex import IntelHex
from swd_readonly import readonly_session

FIELDS=('state abort_code baseline_at gap_at resume_at invalid_at done_at '
        'gap_ticks restored_ticks invalid_gap_ticks unexpected_valid_ticks '
        'last_fault last_updates before_x before_y before_yaw after_x after_y after_yaw '
        'frozen_fb_at frozen_sdo_at frozen_fb_position frozen_sdo_position').split()
SIGNED={'before_x','before_y','before_yaw','after_x','after_y','after_yaw',
        'frozen_fb_position','frozen_sdo_position'}
def decode(raw):
    values=struct.unpack('<'+'I'*len(FIELDS),raw)
    return {k:v-(1<<32) if k in SIGNED and v>=1<<31 else v for k,v in zip(FIELDS,values)}
def validate(row):
    return dict(completed=row['state']==4 and row['abort_code']==0,
        invalidated_within_102ms=row['invalid_at']!=0 and ((row['invalid_at']-row['gap_at'])&0xffffffff)<=102000,
        bounded_gap=5000000<=((row['resume_at']-row['gap_at'])&0xffffffff)<=5020000,
        recovery_observed=10000000<=((row['done_at']-row['resume_at'])&0xffffffff)<=10020000,
        sticky_invalid=row['unexpected_valid_ticks']==0 and row['invalid_gap_ticks']>0 and row['last_fault']==6,
        pose_frozen=all(row['before_'+s]==row['after_'+s] for s in ('x','y','yaw')))
def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--elf',type=Path,required=True)
    p.add_argument('--out',type=Path,required=True)
    p.add_argument('--inspect',action='store_true')
    a=p.parse_args()
    if a.out.exists():p.error('禁止覆盖旧证据')
    with a.elf.open('rb') as f:
        elf=ELFFile(f)
        symbol=next(s for s in elf.get_section_by_name('.symtab').iter_symbols() if s.name=='g_odom_gap_bench')
        address,size=symbol['st_value'],symbol['st_size']
    if size!=4*len(FIELDS) or not 0x20000000<=address<address+size<=0x20020000:
        raise RuntimeError('诊断符号大小或地址不匹配')
    planned=IntelHex(str(a.elf.with_suffix('.hex')))
    with readonly_session() as session:
        segments=[]
        for start,end in planned.segments():
            if not 0x08000000<=start<end<=0x08080000:raise RuntimeError('HEX地址超范围')
            expected=bytes(planned.tobinarray(start=start,end=end-1))
            actual=bytes(session.target.read_memory_block8(start,end-start))
            segments.append(dict(start=start,bytes=end-start,matches=actual==expected,expected_sha256=hashlib.sha256(expected).hexdigest()))
        if not segments or not all(s['matches'] for s in segments):raise RuntimeError('板上HEX不匹配')
        row=decode(bytes(session.target.read_memory_block8(address,size)))
        if row['state']==4:
            second=decode(bytes(session.target.read_memory_block8(address,size)))
            if row!=second:raise RuntimeError('完成诊断未冻结')
    checks=validate(row)
    result=dict(hex_segments=segments,diagnostic=row,checks=checks,passed=all(checks.values()),note='里程计消费者副本模拟断档；真实CAN及速度未中断，不等同于物理CAN断线测试。')
    a.out.write_text(json.dumps(result,ensure_ascii=False,indent=2),encoding='utf-8')
    print(json.dumps(result,ensure_ascii=False,indent=2))
    if not a.inspect and not result['passed']:raise RuntimeError('断档验证未完成或不满足判据')
if __name__=='__main__':main()
