"""Report receive-expiry bounds; motion trace covers one path, not all CAN writes."""

# Resolve both the grouped repository layout and flat exported tool bundles.
from pathlib import Path as _AMR_ToolPath
import sys as _AMR_tool_sys
_AMR_TOOLS_DIR = _AMR_ToolPath(__file__).resolve().parent
if (_AMR_TOOLS_DIR.parent / '_tool_entry.py').is_file():
    _AMR_TOOLS_DIR = _AMR_TOOLS_DIR.parent
if str(_AMR_TOOLS_DIR) not in _AMR_tool_sys.path:
    _AMR_tool_sys.path.insert(0, str(_AMR_TOOLS_DIR))

import argparse,json
from pathlib import Path


def read(path):
    rows=[]
    for line in path.read_text(encoding='utf-8').splitlines():
        try:rows.append(json.loads(line))
        except json.JSONDecodeError:pass  # a live writer may have an unfinished last line
    return rows


def analyze(swd,events):
    samples=[r for r in swd if r['kind']=='sample']
    expiries=[];last=None
    for i,r in enumerate(samples):
        c=r['command']
        if not r['coherent']['command']:continue
        if c['ttl_us']==300000 and c['chassis']['linear']:
            last=(i,r)
        elif last and c['validity']['seq']==0:
            index,live=last;last=None
            stamp=live['command']['validity']['stamp']
            delta=lambda t:((t-stamp)&0xffffffff)/1000
            window=[v for v in samples[index:] if delta(v['end_us'])<=2000]
            zeros=[]
            for wheel in range(2):
                found=next((v for v in window if v['coherent']['motion'] and
                    v['motion']['zero_submitted_mask']&(1<<wheel) and
                    300<=delta(v['motion']['zero_submitted_at'][wheel])<=2000),None)
                zeros.append(delta(found['motion']['zero_submitted_at'][wheel]) if found else None)
            # CAN driver record covers every target caller and preserves the first
            # successful nonzero-to-zero transition across repeated parking zeros.
            all_paths=[]
            baseline=next((v['target_submit'] for v in reversed(samples[:index+1]) if
                v.get('coherent',{}).get('target_submit') and
                (v['target_submit']['valid_mask']&3)==3 and
                all(v['target_submit']['value'][side]!=0 for side in range(2))),None)
            for wheel in range(2):
                found=next((v for v in window if v.get('coherent',{}).get('target_submit') and
                    v['target_submit']['valid_mask']&(1<<wheel) and
                    300<=delta(v['target_submit']['zero_at'][wheel])<=2000 and
                    v['target_submit']['value'][wheel]==0 and baseline is not None and
                    ((v['target_submit']['zero_count'][wheel]-baseline['zero_count'][wheel])&0xffffffff)==1),None)
                all_paths.append(delta(found['target_submit']['zero_at'][wheel]) if found else None)
            valid=[]
            for v in window:
                vel=v['velocity']
                if v['coherent']['velocity'] and vel['sampled'] and vel['converted'] and all(
                    ((v['end_us']-vel[k])&0xffffffff)<100000 for k in ['stamp','left_stamp','right_stamp']):
                    valid.append(v)
            quiet=None;previous=None;confirmed=None
            for v in valid:
                at=delta(v['end_us'])
                if at<300:continue
                near=abs(v['velocity']['left'])<=2 and abs(v['velocity']['right'])<=2
                if not near or (previous is not None and at-previous>100):quiet=None
                if near:
                    if quiet is None:quiet=at
                    if at-quiet>=500:confirmed=dict(first_near_zero_observation_ms=quiet,confirmed_ms=at);break
                previous=at
            expiries.append(dict(target_m_s=live['command']['chassis']['linear']/1000,last_receive_us=stamp,
                lease_ms=delta(live['command']['validity']['valid_until']),
                target_clear_observation_bound_ms=[delta(live['start_us']),delta(r['end_us'])],
                motion_path_first_observed_zero_submission_ms=zeros,
                motion_path_side_gap_ms=abs(zeros[0]-zeros[1]) if all(z is not None for z in zeros) else None,
                all_path_HAL_nonzero_to_zero_ms=all_paths,
                wheel_feedback_near_zero=confirmed,
                timing_status=('all_path_HAL_submission_within_300ms_plus_5ms; mechanical_stop_separate'
                    if all(z is not None and 300<=z<=305 for z in all_paths) else
                    'precise_target_timing_not_accepted'),
                clear_time_limitation='RAM polling only brackets clear time; HAL submission after timeout is a separate exact firmware timestamp'))
    results=[r for r in events if r['kind']=='timeout_step_result']
    cuts=[r for r in events if r['kind']=='publication_stopped']
    assert len(results)==len(cuts)==len(expiries),'ROS results / SWD expiries do not match'
    for result,cut,expiry in zip(results,cuts,expiries):
        assert result['data']['speed_m_s']==expiry['target_m_s']
        writes=[r for r in events if cut['monotonic_s']<=r['monotonic_s']<=result['monotonic_s'] and r['kind'] in ['command','rescue_zero','abort']]
        assert not writes,'publication occurred during silence observation'
        expiry['normal_observation_no_command_or_rescue']=True
    return dict(status='silence_stop_measurements_completed_parent_acceptance_separate',steps=expiries,
        scope='wheels raised; CAN submission is not bus ACK; no claim of complete TC-VT-10 acceptance',
        max_sample_start_gap_ms=max((b['monotonic_s']-a['monotonic_s'])*1000 for a,b in zip(samples,samples[1:])))


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--swd',type=Path,required=True);p.add_argument('--events',type=Path,required=True);p.add_argument('--out',type=Path,required=True);a=p.parse_args()
    result=analyze(read(a.swd),read(a.events));a.out.write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n',encoding='utf-8');print(json.dumps(result,ensure_ascii=False,indent=2))
