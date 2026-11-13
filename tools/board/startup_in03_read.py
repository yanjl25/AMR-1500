"""IN03及启动许可实测读取：运行中只读SWD，不发ROS命令、不清锁存。"""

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
from startup_read import capture, elapsed


def validate(row, *, held, latched, pressed, accepted, rejected,
             readonly=True, permits=0, agent=False, minimum_soc_exclusive=50):
    status = row['supervisor']
    config = row['config']
    safety = row['snapshot']['safety']
    assert status['enabled'] and bool(status['readonly']) == readonly and status['in03_enabled']
    assert bool(config['readonly']) == readonly and config['in03_enabled'] and config['require_manual_boot']
    assert elapsed(row['observed_us']['supervisor'], status['stamp']) < 30000
    assert status['decision']['permits'] == permits
    assert bool(status['decision']['stop_request']) == (permits == 0)
    assert status['reset_accepted'] == accepted and status['reset_rejected'] == rejected
    assert safety['sampled'] and safety['io_valid']
    assert bool(safety['di_bits'] & 0x80) == held
    assert bool(safety['di_bits'] & 8) == pressed
    assert bool(safety['estop']) == latched
    assert not safety['bumper_front'] and not safety['bumper_rear']
    assert elapsed(row['observed_us']['snapshot'], safety['stamp']) < 100000
    # startup_board.s_input is an in-progress scratch buffer, not a published
    # snapshot: do not interpret a partial memset/fill as a validity failure.
    # Validate the published decision and actual source evidence separately.
    assert bool(row['lift']['online']) == agent and bool(row['rotate']['online']) == agent
    if permits:
        assert not readonly and not latched and agent and permits == 11
        assert row['snapshot']['fsm_valid'] and row['snapshot']['fsm'] == 3
        assert status['decision']['blocks'] == 0
    bms = row['snapshot']['bms']
    assert bms['online'] and bms['data_valid'] and not bms['charging']
    assert bms['pack_ma'] >= 0 and bms['soc_permille'] > minimum_soc_exclusive
    assert elapsed(row['observed_us']['snapshot'], bms['sample_stamp']) < bms['sample_ttl']
    assert row['motion']['zero_submitted_mask'] == 3
    for stamp in row['motion']['zero_submitted_at']:
        assert elapsed(row['observed_us']['motion'], stamp) < 350000
    velocity = row['snapshot']['velocity']
    assert velocity['sampled'] and velocity['converted']
    assert velocity['left'] == velocity['right'] == 0
    for stamp in ['left_stamp', 'right_stamp']:
        assert elapsed(row['observed_us']['snapshot'], velocity[stamp]) < 150000
    for axis in ['lift', 'rotate']:
        runtime = row[axis]
        feedback = runtime['feedback']
        assert runtime['drive_target'] == feedback['velocity'] == 0
        assert feedback['position_valid'] and feedback['stopped_confirmed'] and feedback['holding_verified']
        assert elapsed(row['observed_us'][axis], feedback['sampled_at']) < 100000
        assert not runtime['output_fault'] and not runtime['action']['action_id']
        assert not runtime['action']['homed'] and not runtime['action']['position_valid']
    assert not row['rotate_config']['auto_home']
    # Local recovery deliberately consumes the auto-HOME attempt to prevent
    # replay. auto_home_started mirrors that consumed flag, not actual motion.
    if status['recovery_epoch'] <= 1:
        assert not row['rotate']['auto_home_started']
    for item in row.get('stack_report', '').split():
        label, values = item.split('=')
        remaining, capacity = map(int, values.split('/'))
        assert 0 < remaining <= capacity, label


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ['elf', 'expected-hex', 'out']:
        parser.add_argument('--'+name, type=Path, required=True)
    parser.add_argument('--rounds', type=int, default=3)
    parser.add_argument('--interval', type=float, default=1)
    for name in ['held', 'latched', 'pressed']:
        parser.add_argument('--'+name, type=int, choices=[0, 1], required=True)
    parser.add_argument('--readonly', type=int, choices=[0, 1], default=1)
    parser.add_argument('--agent', type=int, choices=[0, 1], default=0)
    parser.add_argument('--permits', type=int, choices=[0, 11], default=0)
    for name in ['accepted', 'rejected']:
        parser.add_argument('--'+name, type=int, required=True)
    args = parser.parse_args()
    if args.out.exists() or not 1 <= args.rounds <= 70 or not 0 <= args.interval <= 5:
        parser.error('Use a new output file, rounds 1..70, interval 0..5')
    record = capture(args.elf, args.expected_hex, args.rounds, args.interval)
    for row in record['samples']:
        try:
            validate(row, held=bool(args.held), latched=bool(args.latched),
                     pressed=bool(args.pressed), accepted=args.accepted, rejected=args.rejected,
                     readonly=bool(args.readonly), permits=args.permits, agent=bool(args.agent))
            row['passed'] = True
        except AssertionError as exc:
            row['passed'] = False
            row['error'] = str(exc) or 'IN03 readonly check failed'
    record['expectations'] = {k: getattr(args, k) for k in
                              ['held', 'latched', 'pressed', 'accepted', 'rejected', 'readonly', 'permits', 'agent']}
    record['passed'] = all(s['passed'] for s in record['samples'])
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(record, ensure_ascii=False, indent=2)+'\n', encoding='utf-8')
    print(json.dumps({'passed': record['passed'], 'samples': len(record['samples']), 'out': str(args.out)}, ensure_ascii=False))
    return int(not record['passed'])


if __name__ == '__main__':
    raise SystemExit(main())
