#!/usr/bin/env python3
"""离线分析v2冻结记录的位置增量；每个TPDO时间只计一次，不连接硬件。"""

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
from pathlib import Path


def delta32(current, previous):
    return ((current - previous + (1 << 31)) % (1 << 32)) - (1 << 31)


def analyze(trace):
    if trace['header']['version'] != 2:
        raise ValueError('位置分析需要v2记录，不能对v1补造编码器证据')
    events = []
    for side, sign, seen_bit in (('left', -1, 1), ('right', 1, 4)):
        previous = None
        for row in trace['rows']:
            if not row['source_flags'] & seen_bit:
                continue
            stamp = row[side + '_tpdo_at']
            if previous is not None and stamp == previous['stamp']:
                continue
            position = row[side + '_position']
            event = dict(side=side, snapshot_at=row['now'], stamp=stamp, position=position,
                         raw_velocity=row[side+'_tpdo_raw'], cmd_valid=row['cmd_valid'],
                         reason=row['reason'], submitted_target=row['submitted_'+side],
                         submit_at=row[side+'_submit_at'], submit_count=row[side+'_submit_count'])
            if previous is not None:
                increment = delta32(position, previous['position'])
                event['delta_counts'] = increment
                event['physical_delta_um'] = increment * sign * 6283 * 100 * 100 / (65536 * 227)
                event['interval_us'] = (stamp - previous['stamp']) & 0xffffffff
                event['negative_velocity_with_reverse_position'] = (
                    row[side+'_tpdo_raw'] * sign < 0 and increment * sign < 0)
            events.append(event)
            previous = dict(stamp=stamp, position=position)
    return dict(events=events, reverse_position_events=[e for e in events if e.get('physical_delta_um',0)<0],
                limitation='基于当前轮参数；去重的任务快照不是完整CAN抓包，首项没有位移基准。')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--input',type=Path,required=True)
    parser.add_argument('--out',type=Path,required=True)
    args = parser.parse_args()
    result = analyze(json.loads(args.input.read_text(encoding='utf-8-sig')))
    args.out.parent.mkdir(parents=True,exist_ok=True)
    with args.out.open('x',encoding='utf-8') as output:
        json.dump(result,output,ensure_ascii=False,indent=2)
    print(json.dumps(result['reverse_position_events'],ensure_ascii=False))


if __name__ == '__main__':
    main()
