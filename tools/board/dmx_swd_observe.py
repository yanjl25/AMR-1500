#!/usr/bin/env python3
"""从正在追加的UDP日志对比SWD连接前后灯带发送计数，不发布控制消息。"""

# Resolve both the grouped repository layout and flat exported tool bundles.
from pathlib import Path as _AMR_ToolPath
import sys as _AMR_tool_sys
_AMR_TOOLS_DIR = _AMR_ToolPath(__file__).resolve().parent
if (_AMR_TOOLS_DIR.parent / '_tool_entry.py').is_file():
    _AMR_TOOLS_DIR = _AMR_TOOLS_DIR.parent
if str(_AMR_TOOLS_DIR) not in _AMR_tool_sys.path:
    _AMR_tool_sys.path.insert(0, str(_AMR_TOOLS_DIR))

import argparse
import json
import re
import time
from pathlib import Path

from swd_readonly import readonly_session

PATTERN = re.compile(r'\[dmx\] f=(\d+) e=(\d+).*?hal=(\d+) dt=(\d+)')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--log', type=Path, required=True)
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--baseline', type=float, default=30)
    parser.add_argument('--after', type=float, default=60)
    parser.add_argument('--rounds', type=int, default=5)
    args = parser.parse_args()
    if args.baseline < 5 or args.after < 5 or not 1 <= args.rounds <= 20:
        parser.error('观察窗口至少5秒，连接次数1至20')
    result = dict(phases={}, connections=[])
    args.out.parent.mkdir(parents=True, exist_ok=True)
    with args.log.open('r', encoding='utf-8', errors='replace') as log:
        log.seek(0, 2)
        def observe(phase, duration):
            rows = []
            deadline = time.monotonic() + duration
            while time.monotonic() < deadline:
                for line in log.readlines():
                    match = PATTERN.search(line)
                    if match:
                        frames, errors, hal, elapsed = map(int, match.groups())
                        rows.append(dict(line=line.strip(), frames=frames, errors=errors,
                                         last_hal=hal, last_duration_ms=elapsed))
                time.sleep(0.2)
            if len(rows) < 3:
                raise RuntimeError(f'{phase}: 未收到足够的新DMX日志，请检查日志监听或板卡供电')
            result['phases'][phase] = dict(rows=rows,
                frames_advanced=rows[-1]['frames'] > rows[0]['frames'],
                error_increase=rows[-1]['errors'] - rows[0]['errors'])
            print(phase, 'frames=', rows[0]['frames'], '->', rows[-1]['frames'],
                  'errors=', rows[0]['errors'], '->', rows[-1]['errors'], flush=True)
            return rows[-1]
        try:
            before = observe('baseline', args.baseline)
            for index in range(args.rounds):
                with readonly_session() as session:
                    target = session.target
                    row = dict(round=index+1, monotonic=time.monotonic(),
                               running=target.is_running(),
                               demcr=target.read32(0xE000EDFC),
                               dwt_ctrl=target.read32(0xE0001000),
                               cyccnt=target.read32(0xE0001004))
                    result['connections'].append(row)
                    print('SWD', json.dumps(row), flush=True)
                time.sleep(1)
            after = observe('after', args.after)
            result['error_increase_across_connections'] = after['errors'] - before['errors']
            result['no_new_errors'] = (
                result['phases']['baseline']['error_increase'] == 0 and
                result['error_increase_across_connections'] == 0)
            all_rows = [row for phase in result['phases'].values() for row in phase['rows']]
            result['counts_monotonic'] = all(
                a['frames'] <= b['frames'] and a['errors'] <= b['errors']
                for a, b in zip(all_rows, all_rows[1:]))
            print('RESULT', json.dumps({k: v for k, v in result.items()
                                       if k not in ('phases', 'connections')}), flush=True)
            if not all(phase['frames_advanced'] for phase in result['phases'].values()):
                raise RuntimeError('灯带帧计数未持续增长或板卡发生重启')
            if not result['counts_monotonic'] or not result['no_new_errors']:
                raise RuntimeError('计数回退或出现新的灯带发送错误，详见记录')
        finally:
            args.out.write_text(json.dumps(result, ensure_ascii=False, indent=2), encoding='utf-8')


if __name__ == '__main__':
    main()
