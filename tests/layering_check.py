# -*- coding: utf-8 -*-
"""分层依赖检查 —— 把 DEVELOPMENT_GUIDE.md 5.2 的禁令变成可执行的检查。

规则（唯一一条，但足够强）：
    编号为 X 的层，只允许 #include 编号 <= X 的层。
    interfaces/ 编号为 0，任何层都可以包含。

于是「下层不得引用上层」自动成立，不需要单独判断方向。

用法：
    python tests/layering_check.py            # 检查，失败返回码 1
    python tests/layering_check.py -v         # 同时打印每个文件的层归属
"""
import os
import re
import sys

# 层编号，越小越底层
LAYERS = {
    "interfaces": 0,
    "platform": 1,
    "comm": 2,
    "drivers": 3,
    "control": 4,
    "services": 5,
    "app": 6,
}

# 不参与检查的目录：厂商库与测试自身
SKIP_DIRS = {
    "Drivers", "Middlewares", "project", "tests", "cmake", "ld", "startup",
    "vendor_src", "vendor_inc", "config",
}

INCLUDE_RE = re.compile(r'^\s*#\s*include\s+"([^"]+)"')
SRC_EXT = (".c", ".h")

VERBOSE = "-v" in sys.argv


def find_root():
    here = os.path.dirname(os.path.abspath(__file__))
    return os.path.dirname(here)          # firmware/


def layer_of(path, root):
    """返回 path 相对 root 的第一段目录名（若在已知层内）。"""
    rel = os.path.relpath(path, root).replace("\\", "/")
    head = rel.split("/")[0]
    return head if head in LAYERS else None


def collect(root):
    files = []
    for dirpath, dirnames, filenames in os.walk(root):
        dirnames[:] = [d for d in dirnames if d not in SKIP_DIRS
                       and not d.startswith(".")]
        for fn in filenames:
            if fn.lower().endswith(SRC_EXT):
                files.append(os.path.join(dirpath, fn))
    return files


def main():
    sys.stdout.reconfigure(encoding="utf-8")
    root = find_root()
    files = collect(root)

    # 文件名 -> 层，用于解析 #include "xxx.h"
    index = {}
    for f in files:
        lay = layer_of(f, root)
        if lay is not None:
            index.setdefault(os.path.basename(f), lay)

    violations = []
    checked = 0

    for f in files:
        lay = layer_of(f, root)
        if lay is None:
            continue
        checked += 1
        rel = os.path.relpath(f, root).replace("\\", "/")
        if VERBOSE:
            print("  L%d  %s" % (LAYERS[lay], rel))

        with open(f, "r", encoding="utf-8", errors="replace") as fh:
            for lineno, line in enumerate(fh, 1):
                m = INCLUDE_RE.match(line)
                if not m:
                    continue
                inc = os.path.basename(m.group(1))
                target = index.get(inc)
                if target is None or target == lay:
                    continue
                if LAYERS[target] > LAYERS[lay]:
                    violations.append(
                        (rel, lineno, m.group(1), lay, target))

    print("layering check: %d files scanned" % checked)
    if not violations:
        print("RESULT: PASS  (no upward dependency)")
        return 0

    print("RESULT: FAIL  (%d violation(s))" % len(violations))
    for rel, lineno, inc, lay, target in violations:
        print("  %s:%d" % (rel, lineno))
        print("      includes \"%s\"" % inc)
        print("      L%d(%s) -> L%d(%s)  : 下层不得依赖上层"
              % (LAYERS[lay], lay, LAYERS[target], target))
    print("")
    print("规则出处：DEVELOPMENT_GUIDE.md 5.2 四条硬性禁令")
    return 1


if __name__ == "__main__":
    sys.exit(main())
