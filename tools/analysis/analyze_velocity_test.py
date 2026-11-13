"""Analyze recorded raised-wheel tests without ROS or target access.

Checks completion and safety consistency; does not invent speed accuracy limits
or equate encoder-derived speed with measured ground speed/braking distance.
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
import math
from pathlib import Path
import statistics


def analyze(rows):
    issues = []
    def check(ok, reason):
        if not ok:
            issues.append(reason)
    steps = [r for r in rows if r['kind'] == 'step_result']
    holds = [r for r in rows if r['kind'] == 'hold_started']
    diag = [r['data'] for r in rows if r['kind'] == 'diag']
    odom = [r for r in rows if r['kind'] == 'odom']
    check([r['data']['speed_m_s'] for r in steps] == [.02, -.02, .5, -.5, 1, -1], 'six requested steps missing or reordered')
    check(len(holds) == len(steps) == 6, 'six hold/result records required')
    check(not any(r['kind'] == 'abort' for r in rows), 'tool aborted')
    check(any(r['kind'] == 'result' and r['data']['status'] == 'completed_measurements' for r in rows), 'final completion missing')
    check(bool(diag) and all(d['interface_version'] == 400 and d['build_id'] == 0x18b2bd59 for d in diag), 'firmware identity mismatch')
    for a, b in zip(diag, diag[1:]):
        check(0 < (b['uptime_ms'] - a['uptime_ms']) % 2**32 < 2**31, 'MCU time reset or not advancing during observed samples')
    for key in ['command_rejected_count', 'command_clamped_count']:
        check(bool(diag) and all(d[key] == [0, 0] for d in diag), key+' nonzero')
    error_keys = ['can_rx_dropped', 'can_busoff_count', 'can_tx_failed', 'ethernet_dma_errors', 'watchdog_unhealthy_count', 'light_tx_errors']
    check(bool(diag) and all(all(d[k] == 0 for k in error_keys) for d in diag), 'bus/watchdog/lighting errors observed')
    for r in rows:
        d = r['data']
        if r['kind'] == 'safety':
            check(d['data_valid'] and not d['safety_latches'] and not d['blocked_directions'] & 15, 'safety blocked chassis')
        if r['kind'] == 'mechanism':
            check(d['init_state'] == 4 and d['motion_allowed'] and d['lift_referenced'] and d['rotate_referenced'], 'mechanism readiness lost')
            check(d['lift_velocity_valid'] and d['rotate_velocity_valid'] and d['lift_velocity'] == d['rotate_velocity'] == 0, 'mechanism invalid or unexpected movement')
            check(d['lift_fault_code'] == d['rotate_fault_code'] == 0, 'mechanism drive fault')
        if r['kind'] == 'command':
            check(math.isfinite(d['linear_x']) and abs(d['linear_x']) <= 1 and d['angular_z'] == 0, 'invalid or excessive command')
    stamps = [r['data']['header']['stamp']['sec']*10**9 + r['data']['header']['stamp']['nanosec'] for r in odom]
    check(all(b > a for a, b in zip(stamps, stamps[1:])), 'odometry sample times not advancing')
    measurements = []
    for hold, result in zip(holds, steps):
        d = result['data']
        zero_at = d['zero_command_at']
        plateau = [r['data']['twist']['twist']['linear']['x'] for r in odom if zero_at-.5 <= r['monotonic_s'] < zero_at]
        hold_duration = zero_at-hold['monotonic_s']
        check(hold_duration >= 1.99 and d['hold_s'] == 2, 'command hold shorter than agreed 2s')
        check(bool(plateau), 'missing last 0.5s odometry samples')
        stopping = [r for r in odom if zero_at <= r['monotonic_s'] <= result['monotonic_s']]
        quiet = None
        for r in stopping:
            v = abs(r['data']['twist']['twist']['linear']['x'])
            quiet = r['monotonic_s'] if v <= .002 and quiet is None else None if v > .002 else quiet
        check(quiet is not None, 'missing near-zero stop feedback')
        measurements.append(dict(target_m_s=d['speed_m_s'], command_hold_observed_s=hold_duration,
            last_half_second_count=len(plateau), last_half_second_mean_m_s=statistics.mean(plateau) if plateau else None,
            last_half_second_min_m_s=min(plateau) if plateau else None,
            last_half_second_max_m_s=max(plateau) if plateau else None,
            first_sustained_near_zero_feedback_after_zero_s=quiet-zero_at if quiet is not None else None,
            stop_observation_including_confirmation_s=d['stop_observation_s'],
            entire_hold_mean_m_s=d['observed_mean']))
    last_command = next((r['data'] for r in reversed(rows) if r['kind'] == 'command'), {})
    check(last_command.get('linear_x') == 0 and last_command.get('angular_z') == 0, 'last command not zero')
    check(bool(odom) and odom[-1]['data']['twist']['twist']['linear']['x'] == 0, 'last odometry velocity not zero')
    return dict(status='completed_raised_functional_checks' if not issues else 'failed', issues=sorted(set(issues)),
        measurements=measurements, row_count=len(rows), diagnostic_samples=len(diag), odometry_samples=len(odom),
        min_free_heap_bytes=min(d['min_free_heap_bytes'] for d in diag) if diag else None,
        min_application_stack_free_bytes=min(d['minimum_stack_free_bytes'] for d in diag) if diag else None,
        command_rx_count_end=diag[-1]['command_rx_count'] if diag else None,
        error_counters={k:[diag[0][k],diag[-1][k]] for k in error_keys} if diag else {},
        user_observation='User confirmed the remaining START steps completed and appeared normal on 2026-10-22; first pair also confirmed normal.',
        speed_accuracy_acceptance='pending agreed tolerance and external calibration',
        limits=['Encoder-derived raised-wheel observations only; no ground distance/speed/braking qualification',
                'Near-zero delay includes ROS acquisition/delivery and 2mm/s threshold; not independent mechanical stop measurement',
                'Tool stop observation includes additional 0.5s confirmation',
                'No 300ms command-loss, Agent loss, BMS loss or emergency-stop fault injection in these six steps',
                'Manual START waits do not continuously spin/record; evidence is not uninterrupted long-duration monitoring'])


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('input', type=Path)
    p.add_argument('--out', type=Path, required=True)
    args = p.parse_args()
    result = analyze([json.loads(x) for x in args.input.read_text(encoding='utf-8').splitlines()])
    args.out.write_text(json.dumps(result, ensure_ascii=False, indent=2)+'\n', encoding='utf-8')
    print(json.dumps(result, ensure_ascii=False, indent=2))
    return int(bool(result['issues']))


if __name__ == '__main__':
    raise SystemExit(main())
