#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""从 Kinco iSMK 手册提取文本并按关键词定位（带页码与上下文）。

⚠️ 关键词一律用 \\uXXXX 转义写在源码里 ✗→✓：
   2026-10-09 实测：把中文直接写进 PowerShell 命令行会被控制台编码毁掉
   （Select-String 收到乱码 ⇒ "不是有效的正则表达式" ✗）⇒ 改在 Python 源码里转义 ✓。
结果写入 `kinco_hits.txt` 再用 read_file 读 ✓（同样绕开控制台编码 ✗）。
"""

# Resolve both the grouped repository layout and flat exported tool bundles.
from pathlib import Path as _AMR_ToolPath
import sys as _AMR_tool_sys
_AMR_TOOLS_DIR = _AMR_ToolPath(__file__).resolve().parent
if (_AMR_TOOLS_DIR.parent / '_tool_entry.py').is_file():
    _AMR_TOOLS_DIR = _AMR_TOOLS_DIR.parent
if str(_AMR_TOOLS_DIR) not in _AMR_tool_sys.path:
    _AMR_tool_sys.path.insert(0, str(_AMR_TOOLS_DIR))

import glob
import io
import sys

PDF_GLOB = r"e:\200 project\45 AMR\Documents\*\Kinco*.pdf"
OUT_TXT = r"e:\200 project\45 AMR\firmware\tools\kinco_manual.txt"
OUT_HIT = r"e:\200 project\45 AMR\firmware\tools\kinco_hits.txt"

KEYWORDS = [
    "\u62b1\u95f8",                       # 抱闸
    "\u62b1\u95f8\u4f7f\u80fd",           # 抱闸使能
    "\u62b1\u95f8\u53cd\u9988",           # 抱闸反馈
    "\u9650\u4f4d",                       # 限位
    "\u6b63\u53cd\u9650",                 # 正反限
    "\u4f7f\u80fd",                       # 使能
    "\u8f93\u5165\u7aef\u53e3",           # 输入端口
    "60FD", "60fd", "603F", "603f",
    "6041", "6060", "6040",
]


def main():
    fs = glob.glob(PDF_GLOB)
    if not fs:
        print("PDF not found: %s" % PDF_GLOB)
        return 1
    path = fs[0]
    try:
        import pypdf
    except ImportError:
        print("pypdf not installed")
        return 1
    r = pypdf.PdfReader(path)
    pages = [(p.extract_text() or "") for p in r.pages]
    io.open(OUT_TXT, "w", encoding="utf-8").write(
        "\n\f\n".join(pages))

    out = io.open(OUT_HIT, "w", encoding="utf-8")
    out.write("PDF: %s  pages=%d\n\n" % (path, len(pages)))
    for k in KEYWORDS:
        pgs = [i + 1 for i, t in enumerate(pages) if k in t]
        out.write("== %s => pages %s\n" % (k, pgs[:24]))
    out.write("\n")
    # 每个关键词给出带页码的原文行（每个关键词最多 30 行，控制篇幅）
    for k in KEYWORDS:
        out.write("---- %s ----\n" % k)
        n = 0
        for i, t in enumerate(pages):
            for ln in t.splitlines():
                if k in ln:
                    out.write("p%03d: %s\n" % (i + 1, ln.strip()[:160]))
                    n += 1
                    if n >= 30:
                        break
            if n >= 30:
                break
        out.write("\n")
    out.close()
    print("written:", OUT_HIT)
    return 0


sys.exit(main())
