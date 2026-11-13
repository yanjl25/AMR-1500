#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""把 PDF 里的内嵌图片导出来，便于直接看图（尺寸/接线/地址表常在图里）。"""

# Resolve both the grouped repository layout and flat exported tool bundles.
from pathlib import Path as _AMR_ToolPath
import sys as _AMR_tool_sys
_AMR_TOOLS_DIR = _AMR_ToolPath(__file__).resolve().parent
if (_AMR_TOOLS_DIR.parent / '_tool_entry.py').is_file():
    _AMR_TOOLS_DIR = _AMR_TOOLS_DIR.parent
if str(_AMR_TOOLS_DIR) not in _AMR_tool_sys.path:
    _AMR_tool_sys.path.insert(0, str(_AMR_TOOLS_DIR))

import io
import os
import sys

from pypdf import PdfReader


def main():
    src, outdir = sys.argv[1], sys.argv[2]
    os.makedirs(outdir, exist_ok=True)
    r = PdfReader(src)
    n = 0
    for pi, page in enumerate(r.pages):
        try:
            imgs = page.images
        except Exception as e:
            print('page %d: %s' % (pi + 1, e))
            continue
        for im in imgs:
            name = 'p%d_%s' % (pi + 1, im.name)
            path = os.path.join(outdir, name)
            with open(path, 'wb') as f:
                f.write(im.data)
            print('%-28s %7d bytes  %s' % (name, len(im.data), path))
            n += 1
    print('total', n)


if __name__ == '__main__':
    main()
