#!/usr/bin/env python3
"""离线核验独立TTL采集：禁止将兜底STOP或旧冻结记录判为TTL通过。"""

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


def check(events,timing):
    sent=[e for e in events if e['kind']=='sent']
    drive=[e for e in events if e['kind']=='drive']
    finished=[e for e in events if e['kind']=='finished']
    stopped=[e for e in events if e['kind']=='refresh_stopped']
    if not sent or not drive or not finished or not stopped:
        raise ValueError('缺少完整发送、反馈、结束或停止刷新证据')
    record=timing['record']
    last=finished[-1]['latest']
    seq=sent[-1]['seq']
    checks=dict(
        pure_ttl_record=timing['complete'] and timing['reference_exact_local'] and
            timing['coherent'] is True and record['state']==3 and record['reason']==1,
        ttl_finish=stopped[-1]['finish']=='ttl',
        no_failure_or_cleanup=not any(e['kind'] in ('failed','cleanup_stop_failed') for e in events),
        only_bounded_forward_velocity=1<=len(sent)<=20 and all(
            e['mode']==1 and e['enable'] and e['speed']==50 and e['angular']==0 and e['ttl']==100 and
            e['seq']==index+1 for index,e in enumerate(sent)),
        sequence_and_acceptance=seq==record['cmd_rx']==last['drive']['last_rx_seq']==last['drive']['last_exec_seq'] and
            last['system']['accepted_commands']==len(sent) and last['system']['rejected_commands']==0,
        current_boot_window=drive[0]['uptime_ms']*1000 <= record['armed_at'] < record['event_observed_at'] and
            record['ended_at']<=drive[-1]['uptime_ms']*1000+1000,
        healthy_stationary_end=last['drive']['velocity_valid'] and last['drive']['left_mm_s']==last['drive']['right_mm_s']==0 and
            last['system']['health_valid'] and last['system']['watchdog_unhealthy_count']==0,
        no_invalid_timing_feedback=record['invalid_feedback_samples']==0)
    return dict(passed=all(checks.values()),checks=checks,relative_us=timing['relative_us'],
        limitation='单次架空TTL截止至HAL提交/近零反馈观测，非机械制动或最坏时延；此次不跨计时回绕。')


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    for name in ('events','timing','out'):
        parser.add_argument('--'+name,type=Path,required=True)
    args=parser.parse_args()
    events=[json.loads(line) for line in args.events.read_text(encoding='utf-8-sig').splitlines() if line.strip()]
    timing=json.loads(args.timing.read_text(encoding='utf-8-sig'))
    result=check(events,timing)
    with args.out.open('x',encoding='utf-8') as out:
        json.dump(result,out,ensure_ascii=False,indent=2)
    print(json.dumps(result,ensure_ascii=False))
    raise SystemExit(0 if result['passed'] else 1)


if __name__=='__main__':
    main()
