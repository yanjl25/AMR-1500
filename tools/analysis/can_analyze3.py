#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""检测举升运动中的异常停顿：目标速度非0、实际速度却持续为0（>150ms）。"""

# Resolve both the grouped repository layout and flat exported tool bundles.
from pathlib import Path as _AMR_ToolPath
import sys as _AMR_tool_sys
_AMR_TOOLS_DIR = _AMR_ToolPath(__file__).resolve().parent
if (_AMR_TOOLS_DIR.parent / '_tool_entry.py').is_file():
    _AMR_TOOLS_DIR = _AMR_TOOLS_DIR.parent
if str(_AMR_TOOLS_DIR) not in _AMR_tool_sys.path:
    _AMR_tool_sys.path.insert(0, str(_AMR_TOOLS_DIR))

import io, os

D = str(_AMR_TOOLS_DIR)
CAN = os.path.join(D, '..', '..', 'Documents', 'can帧截取')

def i32(b):
    v = b[0] | (b[1] << 8) | (b[2] << 16) | (b[3] << 24)
    return v - (1 << 32) if v & (1 << 31) else v

def load(path):
    rows = []
    with io.open(path, encoding='utf-8', errors='replace') as f:
        for ln in f:
            p = ln.rstrip('\n').split('\t')
            if len(p) < 10 or not p[5].strip().startswith('0x'):
                continue
            fid = int(p[5].strip(), 16)
            data = [int(x, 16) for x in p[9].strip().split(' ') if x]
            rows.append((p[2], fid, data))
    return rows

def main():
    for fn in ['托盘下降到底.txt', '托盘顶升到顶.txt']:
        path = os.path.join(CAN, fn)
        rows = load(path)
        # 合并：目标速度(0x403) 与 实际速度/位置(0x283)，按时间排序
        ev = []
        for t, fid, d in rows:
            if fid == 0x283 and len(d) >= 8:
                ev.append((t, 'pos', i32(d[0:4]), i32(d[4:8])))
            elif fid == 0x403 and len(d) >= 4:
                ev.append((t, 'tgt', i32(d[0:4]), 0))
        # 时间->序号：直接用列表顺序（抓包已按时间）
        print('====', fn, '====')
        # 扫描：目标速度绝对值>200000 的持续段内，实际速度==0 且位置不变的连续帧
        cur_tgt = 0
        stall = 0
        stall_start = None
        pos_at_stall = None
        reports = 0
        for t, kind, a, b in ev:
            if kind == 'tgt':
                cur_tgt = a
            else:  # pos
                pos, spd = a, b
                if abs(cur_tgt) > 200000:
                    if spd == 0:
                        if stall == 0:
                            stall_start = t
                            pos_at_stall = pos
                        stall += 1
                    else:
                        if stall >= 10:  # >150ms 停顿
                            reports += 1
                            if reports <= 20:
                                print('  停顿: %s~ 位置=%d 帧数=%d (目标=%d)'
                                      % (stall_start, pos_at_stall, stall, cur_tgt))
                        stall = 0
                else:
                    stall = 0
        if stall >= 10:
            reports += 1
            print('  停顿(尾): %s~ 位置=%d 帧数=%d (目标=%d)'
                  % (stall_start, pos_at_stall, stall, cur_tgt))
        print('  停顿段总数:', reports)

if __name__ == '__main__':
    main()
