#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""按 MS-DOC 规范解析 .doc：FIB → Clx/piece table → 正文。

用法: docx_extract.py <in.doc> <out.txt>
"""

# Resolve both the grouped repository layout and flat exported tool bundles.
from pathlib import Path as _AMR_ToolPath
import sys as _AMR_tool_sys
_AMR_TOOLS_DIR = _AMR_ToolPath(__file__).resolve().parent
if (_AMR_TOOLS_DIR.parent / '_tool_entry.py').is_file():
    _AMR_TOOLS_DIR = _AMR_TOOLS_DIR.parent
if str(_AMR_TOOLS_DIR) not in _AMR_tool_sys.path:
    _AMR_tool_sys.path.insert(0, str(_AMR_TOOLS_DIR))

import io
import struct
import sys

import olefile

FIB_CLX_IDX = 33  # FibRgFcLcb97 中 fcClx/lcbClx 的 0-based 索引


def u16(b, o):
    return struct.unpack_from('<H', b, o)[0]


def u32(b, o):
    return struct.unpack_from('<I', b, o)[0]


def extract(path):
    ole = olefile.OleFileIO(path)
    wd = ole.openstream('WordDocument').read()

    flags = u16(wd, 0x0A)
    table_name = '1Table' if (flags & 0x0200) else '0Table'
    if not ole.exists(table_name):
        table_name = '0Table' if ole.exists('0Table') else '1Table'
    tbl = ole.openstream(table_name).read()

    # ---- FIB: 走到 FibRgFcLcb97 的起点 ----
    csw = u16(wd, 0x20)
    off = 0x22 + csw * 2            # 跳过 fibRgW97
    cslw = u16(wd, off)
    off += 2 + cslw * 4             # 跳过 fibRgLw97
    cbRgFcLcb = u16(wd, off)
    off += 2                        # fibRgFcLcbBlob 起点
    if cbRgFcLcb <= FIB_CLX_IDX:
        raise RuntimeError('FIB too small: cbRgFcLcb=%d' % cbRgFcLcb)

    fcClx = u32(wd, off + FIB_CLX_IDX * 8)
    lcbClx = u32(wd, off + FIB_CLX_IDX * 8 + 4)
    clx = tbl[fcClx:fcClx + lcbClx]

    # ---- Clx: 跳过 Prc 序列(0x01)，定位 Pcdt(0x02) ----
    p = 0
    while p < len(clx) and clx[p] == 0x01:
        cb = u16(clx, p + 1)
        p += 3 + cb
    if p >= len(clx) or clx[p] != 0x02:
        raise RuntimeError('Pcdt not found at %d (clx[0]=%02X)' % (p, clx[0] if clx else -1))
    lcbPlcPcd = u32(clx, p + 1)
    plc = clx[p + 5:p + 5 + lcbPlcPcd]

    # ---- PlcPcd: n+1 个 CP(4B) + n 个 PCD(8B) ----
    n = (len(plc) - 4) // 12
    cps = [u32(plc, i * 4) for i in range(n + 1)]
    out = []
    for i in range(n):
        pcd = plc[(n + 1) * 4 + i * 8:(n + 1) * 4 + i * 8 + 8]
        fc = u32(pcd, 2)
        compressed = bool(fc & 0x40000000)
        off_ = fc & 0x3FFFFFFF
        cch = cps[i + 1] - cps[i]
        if compressed:
            raw = wd[off_ // 2: off_ // 2 + cch]
            out.append(raw.decode('cp1252', errors='replace'))
        else:
            raw = wd[off_: off_ + cch * 2]
            out.append(raw.decode('utf-16-le', errors='replace'))
    return ''.join(out)


def main():
    src, dst = sys.argv[1], sys.argv[2]
    t = extract(src)
    # 去掉控制字符，保留可打印部分
    t = ''.join(ch for ch in t if ch in '\r\n\t' or ch >= ' ')
    io.open(dst, 'w', encoding='utf-8').write(t)
    print('chars', len(t))
    print(t[:4000])


if __name__ == '__main__':
    main()
