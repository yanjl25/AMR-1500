#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""提取 Word 97-2003 (.doc) 里的可读文本 —— 无 Word/antiword 环境下的兜底。

.doc 是 OLE2 复合文档。正文存储方式有二：
  · UTF-16LE（Word 默认）
  · 单字节 GBK / CP1252（国内 2010 年前后的 .doc 绝大多数是这种）
先按 UTF-16 试，字符可打印率低则回退 GBK —— 选可读率高的那种。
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
import re
import sys

PRINTABLE = (
    r'\u0020-\u007e'          # ASCII
    r'\u4e00-\u9fff'          # CJK 统一表意
    r'\u3000-\u303f'          # CJK 标点
    r'\uff00-\uffef'          # 全角
    r'\x0b\x0c'               # 垂直制表/换页
    r'\r\n\t'
)


def score(txt):
    """可读率：CJK 与 ASCII 词数占比越高，越像正文。"""
    cjk = sum(1 for c in txt if '\u4e00' <= c <= '\u9fff')
    asc = sum(1 for c in txt if c.isascii() and (c.isalnum() or c in ' .,%()#:/-'))
    bad = sum(1 for c in txt if c in '\ufffd\u0000' or 0x0080 <= ord(c) <= 0x009f)
    return cjk * 3 + asc - bad * 5


def run(data, enc):
    txt = data.decode(enc, errors='ignore')
    pat = '[' + PRINTABLE + ']{4,}'
    out, prev = [], None
    for m in re.finditer(pat, txt):
        s = m.group(0).strip()
        if len(s) < 4 or not s:
            continue
        # 至少要有内容字符（排除纯标点/符号）
        if not any(c.isalnum() or '\u4e00' <= c <= '\u9fff' for c in s):
            continue
        if s == prev:
            continue
        out.append(s)
        prev = s
    return '\n'.join(out)


def main():
    src, dst = sys.argv[1], sys.argv[2]
    data = io.open(src, 'rb').read()
    best, best_s = '', -1
    for enc in ('gbk', 'utf-16-le', 'cp1252', 'gb18030', 'big5'):
        try:
            t = run(data, enc)
        except Exception:
            continue
        s = score(t)
        if s > best_s:
            best, best_s = t, s
    io.open(dst, 'w', encoding='utf-8').write(best)
    print('chars', len(best), 'score', best_s)
    print(best[:3000])


if __name__ == '__main__':
    main()
