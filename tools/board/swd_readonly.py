#!/usr/bin/env python3
"""运行中SWD只读检查；不暂停、不复位、不烧录、不清DEMCR。

例：python tools/swd_readonly.py --rounds 5 --out build/swd-observation.json
优先 --expected-hex 按实际写入段核对固件。--expected-bin仅比较连续字节，
BIN空洞填充可能与擦除态不同，不能仅据此判断固件版本。
"""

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
import os
import tempfile
import time
from intelhex import IntelHex
from contextlib import contextmanager
from datetime import datetime, timezone
from pathlib import Path

from pyocd.core.helpers import ConnectHelper

READONLY_OPTIONS = {
    'connect_mode': 'attach',
    'resume_on_disconnect': False,
    'auto_unlock': False,
}


@contextmanager
def probe_exclusive(probe):
    """Fail before opening USB if another AMR reader owns this probe.

    OS lock is released on process exit; retain the lock file to avoid races.
    Other debugger applications do not participate in this advisory lock.
    """
    if not probe.isalnum():
        raise ValueError('Invalid probe identifier')
    with (Path(tempfile.gettempdir()) / ('amr-swd-'+probe+'.lock')).open('a+b') as guard:
        if guard.tell() == 0:
            guard.write(b'0')
            guard.flush()
        guard.seek(0)
        try:
            if os.name == 'nt':
                import msvcrt
                msvcrt.locking(guard.fileno(), msvcrt.LK_NBLCK, 1)
            else:
                import fcntl
                fcntl.flock(guard.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
        except OSError as exc:
            raise RuntimeError('SWD探针已被另一AMR读取工具占用；先结束该读取再重试') from exc
        try:
            yield
        finally:
            guard.seek(0)
            if os.name == 'nt':
                msvcrt.locking(guard.fileno(), msvcrt.LK_UNLCK, 1)
            else:
                fcntl.flock(guard.fileno(), fcntl.LOCK_UN)


@contextmanager
def readonly_session(probe='48FE52963630'):
    """保持内核原运行状态。断开时跳过pyOCD清DEMCR的默认分支。

    pyOCD连接本身会初始化调试块，故不称为完全无干扰。
    只用于运行中观测；不向调用者隐含执行halt/resume/reset。
    """
    with probe_exclusive(probe):
        session = ConnectHelper.session_with_chosen_probe(
            blocking=False, unique_id=probe, target_override='stm32f407zetx',
            options=dict(READONLY_OPTIONS))
        if session is None:
            raise RuntimeError('未找到指定SWD探针')
        with session:
            if not session.target.is_running():
                raise RuntimeError('内核未运行；只读工具不会自动恢复运行')
            yield session


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--probe', default='48FE52963630')
    parser.add_argument('--rounds', type=int, default=1)
    parser.add_argument('--interval', type=float, default=1)
    expected_group = parser.add_mutually_exclusive_group()
    expected_group.add_argument('--expected-bin', type=Path,
                                help='连续字节比较，可能受BIN空洞填充影响')
    expected_group.add_argument('--expected-hex', type=Path,
                                help='按HEX实际写入段校验，不比较未写入空洞')
    parser.add_argument('--out', type=Path, required=True)
    args = parser.parse_args()
    if not 1 <= args.rounds <= 20 or args.interval < 0:
        parser.error('rounds必须在1至20之间，interval不得为负')
    expected = args.expected_bin.read_bytes() if args.expected_bin else None
    expected_hex = IntelHex(str(args.expected_hex)) if args.expected_hex else None
    result = dict(options=READONLY_OPTIONS, samples=[])
    try:
        for index in range(args.rounds):
            with readonly_session(args.probe) as session:
                target = session.target
                row = dict(round=index+1,
                           utc=datetime.now(timezone.utc).isoformat(),
                           running=target.is_running(),
                           demcr=target.read32(0xE000EDFC),
                           dwt_ctrl=target.read32(0xE0001000),
                           cyccnt=target.read32(0xE0001004))
                if expected is not None and index == 0:
                    actual = bytes(target.read_memory_block8(0x08000000, len(expected)))
                    row.update(flash_bytes=len(expected),
                               expected_sha256=hashlib.sha256(expected).hexdigest(),
                               actual_sha256=hashlib.sha256(actual).hexdigest(),
                               binary_range_matches=(actual == expected))
                if expected_hex is not None and index == 0:
                    segments = []
                    for start, end in expected_hex.segments():
                        if not 0x08000000 <= start < end <= 0x08080000:
                            raise RuntimeError('HEX写入段不在STM32F407 Flash范围内')
                        planned = bytes(expected_hex.tobinarray(start=start, end=end-1))
                        actual = bytes(target.read_memory_block8(start, end-start))
                        segments.append(dict(start=start, end=end, bytes=end-start,
                            expected_sha256=hashlib.sha256(planned).hexdigest(),
                            actual_sha256=hashlib.sha256(actual).hexdigest(),
                            matches=(actual == planned)))
                    row.update(hex_segments=segments,
                               firmware_matches=bool(segments) and all(s['matches'] for s in segments))
                result['samples'].append(row)
                print(json.dumps(row), flush=True)
            if index + 1 < args.rounds:
                time.sleep(args.interval)
    finally:
        args.out.parent.mkdir(parents=True, exist_ok=True)
        args.out.write_text(json.dumps(result, indent=2), encoding='utf-8')


if __name__ == '__main__':
    main()
