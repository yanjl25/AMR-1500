"""Assess real RK->Agent->STM32 inhibited observation; no commands or writes."""
from pathlib import Path
import collections,json
out=Path(__file__).resolve().parent
rows=[json.loads(s) for s in (out/'target-readonly.jsonl').read_text(encoding='utf-8').splitlines()]
topics=collections.defaultdict(list)
for row in rows:
    if 'topic' in row:topics[row['topic']].append(row)
issues=[]
def check(condition,text):
    if not condition:issues.append(text)
required=['/firmware_diagnostics','/mechanism_state','/system_status','/safety_state','/battery_state','/wheel/odom']
for topic in required:check(bool(topics[topic]),'missing '+topic)
if all(topics[t] for t in required):
    for topic in required:
        records=topics[topic];check(records[-1]['monotonic_s']-records[0]['monotonic_s']>=60,'less than 60s '+topic)
    diag=[r['message'] for r in topics['/firmware_diagnostics']]
    check(all(d['interface_version']==400 and d['build_id']==0x918f99a3 for d in diag),'firmware identity mismatch')
    check(all(d['startup_permits']==0 and d['reset_accepted']==0 for d in diag),'startup gate/reset unexpected')
    check(all(d['motor_feedback_valid_bits']==15 and d['motor_target_valid_bits']==15 for d in diag),'not all four axes have fresh actual/target observations')
    check(all(d['motor_velocity_raw']==[0]*4 and d['motor_target_raw']==[0]*4 for d in diag),'nonzero actual/target speed')
    check(all(d['free_heap_bytes']>0 and d['min_free_heap_bytes']>0 and d['stack_measurement_valid'] and d['minimum_stack_free_bytes']>0 for d in diag),'heap/stack evidence missing or exhausted')
    for a,b in zip(diag,diag[1:]):check(0<(b['uptime_ms']-a['uptime_ms'])%2**32<2**31,'diagnostic uptime did not advance')
    for row in topics['/safety_state']:
        m=row['message'];check(m['data_valid'] and m['di_bits']&128 and m['safety_latches']&1 and m['blocked_directions']==255,'ESTOP/safety inhibit invalid')
    for row in topics['/mechanism_state']:
        m=row['message'];check(m['init_state']==1 and not m['motion_allowed'] and not m['lift_referenced'] and not m['rotate_referenced'],'HOME/permission unexpectedly active')
    for row in topics['/system_status']:
        m=row['message'];check(m['agent_online'] and m['fsm_valid'],'Agent/state invalid');check(m['light_state_valid'] and m['light_last_send_ok'],'DMX status invalid')
    for row in topics['/battery_state']:
        m=row['message'];check(m['bms_online'] and m['data_valid'] and not m['charging'],'BMS monitoring invalid')
    for row in topics['/wheel/odom']:
        t=row['message']['twist']['twist'];check(t['linear']['x']==0 and t['angular']['z']==0,'nonzero odometry velocity')
    metrics={'diagnostic_count':len(diag),'min_free_heap_bytes':min(d['min_free_heap_bytes'] for d in diag),
        'min_application_stack_free_bytes':min(d['minimum_stack_free_bytes'] for d in diag),
        'max_motor_feedback_age_ms':max(max(d['motor_feedback_age_ms']) for d in diag),
        'max_motor_target_age_ms':max(max(d['motor_target_age_ms']) for d in diag),
        'command_rx_count_start_end':[diag[0]['command_rx_count'],diag[-1]['command_rx_count']],
        'counters_start_end':{key:[diag[0][key],diag[-1][key]] for key in ['can_rx_dropped','can_busoff_count','can_tx_failed','ethernet_dma_errors','watchdog_unhealthy_count','light_tx_frames','light_tx_errors']},
        'last_lights':topics['/system_status'][-1]['message'],
        'last_mechanism':topics['/mechanism_state'][-1]['message']}
else:metrics={}
result={'status':'passed' if not issues else 'failed','scope':'held-ESTOP real RK existing Agent -> new STM32 firmware observation; no motion acceptance',
 'build_id':'0x918f99a3','issues':sorted(set(issues)),
 'topics':{t:{'count':len(topics[t]),'span_s':round(topics[t][-1]['monotonic_s']-topics[t][0]['monotonic_s'],3) if topics[t] else 0} for t in required},
 'metrics':metrics,'physical_observation_confirmation':'not_collected_after_flash','HOME_motion_tests':'not_run','motion_commands_published':False}
(out/'readonly-assessment.json').write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n',encoding='utf-8')
print(json.dumps(result,ensure_ascii=False,indent=2))
raise SystemExit(bool(issues))
