#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""深入分析举升(0x283 TPDO位置/速度, 0x403 RPDO3目标速度)的时序。"""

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
        pos, spd, tgt = [], [], []
        t0 = None
        for t, fid, d in rows:
            if fid == 0x283 and len(d) >= 8:
                pos.append((t, i32(d[0:4])))
                spd.append((t, i32(d[4:8])))
            elif fid == 0x403 and len(d) >= 4:
                tgt.append((t, i32(d[0:4])))
        p = [x[1] for x in pos]
        s = [x[1] for x in spd]
        g = [x[1] for x in tgt]
        print('====', fn, '====')
        print('  位置: 首=%d 尾=%d min=%d max=%d' % (p[0], p[-1], min(p), max(p)))
        print('  实际速度: 非零样本=%d 范围=[%d..%d]' %
              (sum(1 for x in s if x), min(s), max(s)))
        print('  目标速度: 非零样本=%d 范围=[%d..%d]' %
              (sum(1 for x in g if x), min(g), max(g)))
        # 找"目标非0但位置不再变化"的窗口：目标非0期间，位置最后定格值
        print('  时间跨度: %s -> %s' % (pos[0][0], pos[-1][0]))

if __name__ == '__main__':
    main()
