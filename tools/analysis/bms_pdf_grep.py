#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""从百维 BMS 协议 PDF 提取文本并定位 0x11 监控2 的字段布局。"""

# Resolve both the grouped repository layout and flat exported tool bundles.
from pathlib import Path as _AMR_ToolPath
import sys as _AMR_tool_sys
_AMR_TOOLS_DIR = _AMR_ToolPath(__file__).resolve().parent
if (_AMR_TOOLS_DIR.parent / '_tool_entry.py').is_file():
    _AMR_TOOLS_DIR = _AMR_TOOLS_DIR.parent
if str(_AMR_TOOLS_DIR) not in _AMR_tool_sys.path:
    _AMR_tool_sys.path.insert(0, str(_AMR_TOOLS_DIR))

import glob, io, sys
from pypdf import PdfReader

def main():
    fs = glob.glob(r'e:\200 project\45 AMR\Documents\**\*BMS*.pdf', recursive=True)
    if not fs:
        print('not found')
        return 1
    r = PdfReader(fs[0])
    pages = [p.extract_text() or '' for p in r.pages]
    txt = io.open(r'e:\200 project\45 AMR\firmware\tools\bms_manual.txt',
                  'w', encoding='utf-8')
    txt.write('\n\f\n'.join(pages))
    txt.close()
    print('pages', len(pages))
    # 定位 0x11 相关页
    for i, t in enumerate(pages):
        if '0x11' in t or ('11' in t and ('监控' in t or '监测' in t)):
            print('=== page', i + 1, '===')
            print(t[:2000])
            print()

if __name__ == '__main__':
    sys.exit(main())
