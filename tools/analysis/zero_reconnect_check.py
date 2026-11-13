#!/usr/bin/env python3
"""离线核验零速测试后的Agent重连记录；不连接板卡、不发送命令。

before为seq2零速执行记录；after为重连后至少10秒all-states记录。
UDP证据须由操作方在断线及重连窗口另行截取，保持原始日志。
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
import json
from pathlib import Path


def load(path):
    return [json.loads(line) for line in path.read_text(encoding='utf-8-sig').splitlines() if line.strip()]


def check(before, after, udp):
    finished = [r for r in before if r['kind'] == 'finished']
    if not finished:
        raise ValueError('before缺少成功完成记录')
    old = finished[-1]['latest']
    groups = {k: [r for r in after if r['kind'] == k]
              for k in ('drive', 'safety', 'mechanism', 'battery', 'system')}
    if not all(groups.values()):
        raise ValueError('after缺少状态Topic')
    new = {k: g[-1] for k, g in groups.items()}
    duration = after[-1]['monotonic'] - after[0]['monotonic']
    checks = {
        'duration_at_least_10s': duration >= 10,
        'baseline_seq2': old['drive']['last_rx_seq'] == old['drive']['last_exec_seq'] == 2,
        'prior_expiry_evidence': any(r['kind'] == 'verified_expiry_path' for r in before),
        'sequence_reset_and_no_replay': all(r['last_rx_seq'] == r['last_exec_seq'] == 0 and
            r['command_tracking_valid'] for r in groups['drive']),
        'continuous_valid_zero': all(r['velocity_valid'] and all(r[k] == 0 for k in
            ('left_mm_s', 'right_mm_s', 'feedback_linear_mm_s', 'feedback_angular_mrad_s')) for r in groups['drive']),
        'safe_stationary_conditions': all(r['data_valid'] and r['di_bits'] == 5 and
            r['safety_latches'] == 0 and not r['blocked_directions'] & 15 for r in groups['safety']),
        'mechanism_stationary': all(r['lift_status_valid'] and r['rotate_status_valid'] and
            r['lift_state'] == r['rotate_state'] == 1 and
            r['lift_fault_code'] == r['rotate_fault_code'] == 0 for r in groups['mechanism']),
        'bms_valid': all(r['data_valid'] and r['bms_online'] and r['temperature_valid'] for r in groups['battery']),
        'counters_unchanged': all(r['accepted_commands'] == old['system']['accepted_commands'] and
            r['rejected_commands'] == old['system']['rejected_commands'] for r in groups['system']),
        'no_board_restart': all(r['reset_cause_bits'] == old['system']['reset_cause_bits'] and
            r['uptime_ms'] > old['system']['uptime_ms'] for r in groups['system']),
        'healthy_and_light_errors_unchanged': all(r['health_valid'] and r['agent_online'] and
            r['watchdog_unhealthy_count'] == 0 and r['light_state_valid'] and
            r['light_tx_errors'] == old['system']['light_tx_errors'] for r in groups['system']),
        'fresh_uptime_order': all(all(b['uptime_ms'] > a['uptime_ms'] for a, b in zip(g, g[1:]))
            for g in groups.values()),
        'udp_nocmd_zero': any('[motor]' in line and '| NOCMD ' in line and 'cmd=0,0' in line
            for line in udp.splitlines()),
    }
    return dict(duration_s=duration, checks=checks, passed=all(checks.values()),
                counts={k: len(g) for k, g in groups.items()}, latest=new,
                limitation='仅验证重连后不恢复旧命令；断线时TTL可能已先过期，不测停车时延')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('before', 'after', 'udp-log', 'out'):
        parser.add_argument('--' + name, type=Path, required=True)
    args = parser.parse_args()
    # Use exclusive output creation so a new run never overwrites prior evidence.
    result = check(load(args.before), load(args.after), args.udp_log.read_text(encoding='utf-8-sig'))
    args.out.parent.mkdir(parents=True, exist_ok=True)
    with args.out.open('x', encoding='utf-8') as output:
        json.dump(result, output, ensure_ascii=False, indent=2)
    print(json.dumps(dict(passed=result['passed'], checks=result['checks']), ensure_ascii=False))
    raise SystemExit(0 if result['passed'] else 1)


if __name__ == '__main__':
    main()
