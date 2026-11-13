#!/usr/bin/env python3
"""只读离线核验架空Agent掉线后的重连，不连接硬件或发布命令。"""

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


def check(before, after):
    request=before['request']
    old=request['latest']['system']
    groups={k:[r for r in after if r['kind']==k] for k in ('drive','safety','mechanism','battery','system')}
    if not all(groups.values()):
        raise ValueError('缺少五类状态Topic')
    accepted=groups['system'][0]['accepted_commands']
    checks=dict(
        offline_evidence_passed=before['passed'] and not before['docker_state']['Running'],
        duration_at_least_10s=after[-1]['monotonic']-after[0]['monotonic']>=10,
        valid_zero_no_old_sequence=all(r['velocity_valid'] and r['command_tracking_valid'] and
            r['last_rx_seq']==r['last_exec_seq']==0 and all(r[k]==0 for k in
            ('left_mm_s','right_mm_s','feedback_linear_mm_s','feedback_angular_mrad_s')) for r in groups['drive']),
        safety_allows_but_no_motion=all(r['data_valid'] and r['di_bits']==5 and
            r['safety_latches']==0 and not r['blocked_directions']&15 for r in groups['safety']),
        mechanism_static=all(r['lift_status_valid'] and r['rotate_status_valid'] and
            r['lift_state']==r['rotate_state']==1 and r['lift_fault_code']==r['rotate_fault_code']==0
            for r in groups['mechanism']),
        bms_valid=all(r['data_valid'] and r['bms_online'] and r['temperature_valid'] for r in groups['battery']),
        accepted_bounded_and_no_new_commands=1<=accepted<=request['last_seq'] and
            all(r['accepted_commands']==accepted and r['rejected_commands']==0 for r in groups['system']),
        no_mcu_restart=all(r['reset_cause_bits']==old['reset_cause_bits'] and r['uptime_ms']>old['uptime_ms']
            for r in groups['system']),
        healthy=all(r['health_valid'] and r['agent_online'] and r['watchdog_unhealthy_count']==0 and
            r['light_state_valid'] and r['light_tx_errors']==old['light_tx_errors'] for r in groups['system']),
        increasing_uptimes=all(all(b['uptime_ms']>a['uptime_ms'] for a,b in zip(rows,rows[1:]))
            for rows in groups.values()))
    return dict(passed=all(checks.values()),checks=checks,counts={k:len(v) for k,v in groups.items()},
                latest={k:v[-1] for k,v in groups.items()},
                limitation='掉线期间TTL保留，停车归因和精确时延未区分；仅架空测试')


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    for name in ('before','after','out'):
        parser.add_argument('--'+name,type=Path,required=True)
    args=parser.parse_args()
    before=json.loads(args.before.read_text(encoding='utf-8-sig'))
    after=[json.loads(line) for line in args.after.read_text(encoding='utf-8-sig').splitlines() if line.strip()]
    result=check(before,after)
    with args.out.open('x',encoding='utf-8') as out:
        json.dump(result,out,ensure_ascii=False,indent=2)
    print(json.dumps(dict(passed=result['passed'],checks=result['checks']),ensure_ascii=False))
    raise SystemExit(0 if result['passed'] else 1)


if __name__=='__main__':
    main()
