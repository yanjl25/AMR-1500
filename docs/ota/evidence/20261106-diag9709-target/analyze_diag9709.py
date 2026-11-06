import json
from pathlib import Path

root = Path('build')
rows = [json.loads(line) for line in (root/'ota-diag9709-target-20261106.jsonl').read_text(encoding='utf-8').splitlines()]
samples = [r for r in rows if r['event'] == 'sample']
assert samples and rows[-1]['event'] == 'capture_ended'
assert rows[-1]['control_terminal_observed']
baseline = samples[0]['values']
late_max = [max(s['values']['watchdog_slots'][i]['late_count'] for s in samples) for i in range(10)]
late_base = [x['late_count'] for x in baseline['watchdog_slots']]
unhealthy = max(s['values']['watchdog_unhealthy_count'] for s in samples)
faults = [s['elapsed_s'] for s in samples if s['values']['cpu_fault']['cfsr'] or s['values']['cpu_fault']['hfsr'] or s['values']['rtos_fault']['kind']]
clock_backwards = [(a['elapsed_s'],b['elapsed_s']) for a,b in zip(samples,samples[1:]) if b['tick_ms'] < a['tick_ms']]
reset_causes = sorted(set(s['values']['reset_cause'] for s in samples))
network = [json.loads(line) for line in (root/'ota-diag9709-network-20261106.jsonl').read_text(encoding='utf-8').splitlines()]
transfer = next((x for x in network if x.get('command') == 'transfer' and x['event'] == 'command_ok'),None)
summary = dict(date='2026-11-06',actual_installed='0x9709b3e0',attempts=1,
    candidate_bytes=350916,application_bytes=350852,application_crc32='49bc1dc8',
    capture_samples=len(samples),capture_end=rows[-1],
    late_baseline=late_base,late_maximum=late_max,
    unhealthy_baseline=baseline['watchdog_unhealthy_count'],unhealthy_maximum=unhealthy,
    watchdog_pass=late_max==late_base and unhealthy==baseline['watchdog_unhealthy_count'],
    cpu_rtos_fault_samples=faults,clock_backwards=clock_backwards,reset_causes=reset_causes,
    target_signals=[dict(elapsed_s=s['elapsed_s'],signals=s['signals']) for s in samples if s.get('signals')],
    network_terminal=network[-1],transfer=transfer,
    first_sample_maintenance=baseline['maintenance'],final_maintenance=samples[-1]['values']['maintenance'],
    final_supervisor=samples[-1]['values']['supervisor'],
    max_finish_bytes=max(s['values']['worker']['download']['finish']['bytes'] for s in samples),
    pending='Physical post readback and final readonly checks required before final acceptance')
(root/'ota-diag9709-analysis-20261106.json').write_text(json.dumps(summary,ensure_ascii=False,indent=2)+'\n',encoding='utf-8')
print(json.dumps({k:summary[k] for k in ['capture_samples','watchdog_pass','late_maximum','unhealthy_maximum','cpu_rtos_fault_samples','clock_backwards','reset_causes','network_terminal','max_finish_bytes']},ensure_ascii=False))
