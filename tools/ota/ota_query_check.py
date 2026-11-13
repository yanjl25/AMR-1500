"""Bounded QUERY-only checks; flush each observation, stop at the first failure.

Run on RK directly, or on PC with --rk (SSH key or interactive authentication).
No passwords/tokens are accepted or saved. No retries or mutating commands.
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
from datetime import datetime, timezone
import json
from pathlib import Path
import re
import shlex
import subprocess
import time


def command(rk=None, container='amr_ota', interactive=False):
    if not re.fullmatch(r'[a-zA-Z0-9][a-zA-Z0-9_.-]*', container):
        raise ValueError('Invalid container name')
    remote = ['docker', 'exec', '--user', '1000:1000', container,
              'python3', '/opt/amr_ota/ota_tcp.py', 'call', 'query']
    if rk is None:
        if interactive:
            raise ValueError('Interactive SSH requires --rk')
        return remote
    if not re.fullmatch(r'[a-zA-Z0-9_][a-zA-Z0-9_.@:-]*', rk):
        raise ValueError('Invalid SSH target')
    return ['ssh', '-o', 'BatchMode=no' if interactive else 'BatchMode=yes',
            '-o', 'ConnectTimeout=5', '--', rk, shlex.join(remote)]


def text(value):
    return value.decode('utf-8', errors='replace') if isinstance(value, bytes) else (value or '')


def check_identity(q, build, crc):
    expected = dict(active_version=build, active_crc32=crc, persistent_state=1,
                    candidate_bytes=0, interface=401, boot_abi=2,
                    board_class=0xf4070001, app_base=0x08010000, capabilities=1)
    if not isinstance(q, dict):
        raise ValueError('Response is not an object')
    wrong = {key: dict(expected=value, actual=q.get(key))
             for key, value in expected.items() if q.get(key) != value}
    if wrong:
        raise ValueError('QUERY identity/state mismatch: ' + json.dumps(wrong))


def run_checks(output, argv, build, crc, count=20, interval=1, timeout=15,
               runner=subprocess.run, sleeper=time.sleep):
    if not (1 <= count <= 60 and 0 <= interval <= 60 and 1 <= timeout <= 60 and
            0 <= build <= 0xffffffff and 0 <= crc <= 0xffffffff):
        raise ValueError('Invalid bounds')
    # Exclusive create happens before the first subprocess/device operation.
    with Path(output).open('x', encoding='utf-8', newline='\n') as stream:
        def emit(row):
            row['utc'] = datetime.now(timezone.utc).isoformat()
            stream.write(json.dumps(row, ensure_ascii=False) + '\n')
            stream.flush()
            import os
            os.fsync(stream.fileno())
        emit(dict(event='start', command=argv, count=count, interval_s=interval,
                  timeout_s=timeout, expected_build=build, expected_crc32=crc,
                  retries=0, opcodes=['QUERY']))
        passed = 0
        for index in range(1, count + 1):
            began = time.monotonic_ns()
            row = dict(event='attempt', index=index, start_monotonic_ns=began,
                       stdout='', stderr='', ok=False)
            try:
                result = runner(argv, capture_output=True, text=True, timeout=timeout)
                row.update(exit=result.returncode, stdout=text(result.stdout), stderr=text(result.stderr))
                if result.returncode:
                    raise ValueError('Query command exited nonzero')
                q = json.loads(row['stdout'])
                check_identity(q, build, crc)
                row.update(ok=True, result=q)
            except subprocess.TimeoutExpired as error:
                row.update(error_class='TimeoutExpired', error='Query command timed out',
                           stdout=text(error.stdout), stderr=text(error.stderr))
            except (OSError, ValueError) as error:
                row.update(error_class=type(error).__name__, error=str(error))
            row['elapsed_s'] = (time.monotonic_ns() - began) / 1e9
            emit(row)
            if not row['ok']:
                emit(dict(event='end', status='FAILED', passed=passed,
                          failed_index=index, planned=count, retries=0))
                return False
            passed += 1
            if index < count:
                sleeper(interval)
        emit(dict(event='end', status='PASSED_bounded_query_only', passed=passed, planned=count,
                  retries=0, limitation='Not long-run, admission revocation, upload or installation validation'))
        return True


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--rk', help='Omit when running directly on RK')
    p.add_argument('--container', default='amr_ota')
    p.add_argument('--interactive-auth', action='store_true')
    p.add_argument('--expect-build', type=lambda x: int(x, 0), required=True)
    p.add_argument('--expect-crc', type=lambda x: int(x, 0), required=True)
    p.add_argument('--count', type=int, default=20)
    p.add_argument('--interval', type=float, default=1)
    p.add_argument('--timeout', type=float, default=15)
    p.add_argument('--output', type=Path, required=True)
    a = p.parse_args()
    try:
        ok = run_checks(a.output, command(a.rk, a.container, a.interactive_auth),
                        a.expect_build, a.expect_crc, a.count, a.interval, a.timeout)
    except (OSError, ValueError) as error:
        p.exit(2, f'Check not started: {error}\n')
    print(json.dumps(dict(ok=ok, evidence=str(a.output), retries=0)))
    raise SystemExit(0 if ok else 1)


if __name__ == '__main__':
    main()
