#!/usr/bin/env python3
"""只读核对ELF对应HEX并导出冻结的架空轮诊断；不暂停/重启内核。"""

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

FIELDS = ('now rx exec cmd_stamp cmd_until cmd_mode cmd_enable cmd_linear cmd_angular '
          'cmd_valid active reason drive_left drive_right left_tpdo_raw left_tpdo_at '
          'left_sdo_raw left_sdo_at left_selected_at source_flags left_sdo_target '
          'right_tpdo_raw right_tpdo_at right_sdo_raw right_sdo_at right_selected_at '
          'right_sdo_target left_mm_s right_mm_s angular_mrad_s feedback_valid successful_pairs').split()
SIGNED = {'cmd_linear','cmd_angular','drive_left','drive_right','left_tpdo_raw','left_sdo_raw',
          'left_sdo_target','right_tpdo_raw','right_sdo_raw','right_sdo_target','left_mm_s',
          'right_mm_s','angular_mrad_s'}
V2_FIELDS = ('left_position right_position submitted_left submitted_right left_submit_at '
             'right_submit_at left_submit_count right_submit_count submit_valid_mask').split()
SIGNED.update(('left_position','right_position','submitted_left','submitted_right'))
HEADER = 'magic version capacity row_bytes write count state trigger started_at ended_at'.split()


def decode(blob):
    header = dict(zip(HEADER, struct.unpack_from('<10I', blob)))
    row_bytes = {1:128, 2:164}.get(header['version'])
    if (header['magic'] != 0x57485452 or row_bytes is None or
            header['capacity'] != 96 or header['row_bytes'] != row_bytes or
            header['write'] >= 96 or not 0 <= header['count'] <= 96):
        raise ValueError('诊断ABI或环形索引不符合预期')
    if header['state'] != 2:
        raise ValueError('尚未冻结，不能把变化中的内存视为完整证据')
    if len(blob) != 40 + 96*row_bytes:
        raise ValueError('诊断内存长度不完整')
    first = header['write'] if header['count'] == 96 else 0
    rows = []
    fields = FIELDS + (V2_FIELDS if header['version'] == 2 else [])
    for i in range(header['count']):
        values = struct.unpack_from('<' + str(len(fields)) + 'I', blob, 40 + ((first+i)%96)*row_bytes)
        row = {key: value-(1<<32) if key in SIGNED and value & (1<<31) else value
               for key,value in zip(fields,values)}
        row['elapsed_us'] = (row['now']-header['started_at']) & 0xffffffff
        rows.append(row)
    return dict(header=header, rows=rows,
                note='5ms任务快照，包含缓存；不是每帧CAN抓包或双轴同刻物理测量')


def main():
    # Offline decoding needs only the standard library. Hardware/ELF helpers
    # are loaded only for an explicitly requested SWD capture.
    from elftools.elf.elffile import ELFFile
    from intelhex import IntelHex
    from swd_readonly import readonly_session
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--elf', type=Path, required=True)
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--inspect', action='store_true', help='只记录头部，可在未冻结时检查待触发状态')
    args = parser.parse_args()
    if args.out.exists() or args.out.with_suffix('.bin').exists():
        parser.error('输出文件已存在，不能覆盖证据')
    with args.elf.open('rb') as source:
        elf = ELFFile(source)
        symbol = next(s for s in elf.get_section_by_name('.symtab').iter_symbols() if s.name == 'g_wheel_trace')
        address, size = symbol['st_value'], symbol['st_size']
    if size not in (40 + 96*128, 40 + 96*164) or not 0x20000000 <= address < address+size <= 0x20020000:
        raise RuntimeError('ELF诊断符号大小或SRAM地址异常')
    planned = IntelHex(str(args.elf.with_suffix('.hex')))
    with readonly_session() as session:
        for start,end in planned.segments():
            if not 0x08000000 <= start < end <= 0x08080000:
                raise RuntimeError('HEX范围不合法')
            if bytes(session.target.read_memory_block8(start,end-start)) != bytes(planned.tobinarray(start=start,end=end-1)):
                raise RuntimeError('板上HEX身份不匹配，拒绝按此ELF读取RAM')
        first = bytes(session.target.read_memory_block8(address,40))
        if args.inspect:
            result = dict(header=dict(zip(HEADER,struct.unpack('<10I',first))),address=address)
            blob = None
        else:
            blob = bytes(session.target.read_memory_block8(address,size))
            last = bytes(session.target.read_memory_block8(address,40))
            if first != blob[:40] or first != last:
                raise RuntimeError('诊断头部变化，拒绝保存不一致记录')
            result = decode(blob)
            result['address'] = address
    args.out.parent.mkdir(parents=True,exist_ok=True)
    if blob is not None:
        with args.out.with_suffix('.bin').open('xb') as output:
            output.write(blob)
    with args.out.open('x',encoding='utf-8') as output:
        json.dump(result,output,ensure_ascii=False,indent=2)
    print(json.dumps(result['header']))


if __name__ == '__main__':
    main()
