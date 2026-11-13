"""Pure checks for independent rotation Agent-loss observations."""

# Resolve both the grouped repository layout and flat exported tool bundles.
from pathlib import Path as _AMR_ToolPath
import sys as _AMR_tool_sys
_AMR_TOOLS_DIR = _AMR_ToolPath(__file__).resolve().parent
if (_AMR_TOOLS_DIR.parent / '_tool_entry.py').is_file():
    _AMR_TOOLS_DIR = _AMR_TOOLS_DIR.parent
if str(_AMR_TOOLS_DIR) not in _AMR_tool_sys.path:
    _AMR_tool_sys.path.insert(0, str(_AMR_TOOLS_DIR))

import re
from rotate_startup_guard import check_position_states,require_age

def live_states(latest,now,stationary=False):
    check_position_states(latest,now,stationary=stationary)
    s=latest['safety'][1];y=latest['system'][1]
    assert s['blocked_directions']==0 and s['safety_latches']==0
    assert y['accepted_commands']==0 and y['rejected_commands']==0

def preflight_runtime(r):
    s=r['snapshot_safety'];b=r['snapshot_bms'];v=r['snapshot_velocity'];m=r['snapshot_mechanism'];rot=r['s_status']
    assert r['running'] and r['firmware_matches'] and not r['pe2_high']
    assert s['io_valid'] and s['sampled'] and not s['di_bits']&0xb0 and not s['estop'] and not s['blocked_directions']
    assert not s['bumper_front'] and not s['bumper_rear'] and not s['bms_offline']
    assert b['online'] and b['data_valid'] and not b['charging'] and b['pack_ma']>=0
    require_age(r['now_us'],b['sample_stamp'],b['sample_ttl'],'BMS')
    require_age(r['now_us'],s['stamp'],100000,'Safety')
    require_age(r['now_us'],rot['feedback']['sampled_at'],100000,'Rotation')
    assert v['sampled'] and v['converted'] and v['left']==v['right']==0
    assert m['lift']['state']==m['rotate']['state']==1 and not m['lift']['fault_code'] and not m['rotate']['fault_code']
    assert not r['amr_lift_config']['action']['calibrated']
    assert rot['online'] and rot['motion_permitted'] and not rot['output_fault']
    assert rot['drive_target']==rot['feedback']['velocity']==0
    assert rot['feedback']['holding_verified'] and rot['feedback']['stopped_confirmed']
    assert rot['action']['homed'] and rot['action']['position_valid']

def forward_raw_motion(row,positive_drive_sign):
    """CCW physical positive maps to the configured raw drive polarity."""
    assert positive_drive_sign in (-1,1),'Unreviewed drive polarity'
    return row['velocity']*positive_drive_sign>0 and row['target']*positive_drive_sign>0

def udp(tail,*,moving,max_velocity=4748426,max_target=3165620):
    lines=tail.splitlines();a=[x for x in lines if '[amr]' in x][-1]
    w=[x for x in lines if '[motor]' in x][-1];m=[x for x in lines if '[mech]' in x][-1]
    di=int(re.search(r'\bdi=([0-9a-fA-F]+)',a).group(1),16)
    assert not di&0xb0 and 'wd_bad=0' in a and 'bms=1' in a,'Safety input/BMS/health changed'
    assert [int(v) for v in re.findall(r'\bvel=(-?\d+)',w)]==[0,0],'Wheel movement'
    vel=[int(v) for v in re.findall(r'\bvel=(-?\d+)',m)]
    target=[int(v) for v in re.findall(r'\btgt=(-?\d+)',m)]
    pos=[int(v) for v in re.findall(r'\bpos=(-?\d+)',m)]
    assert len(vel)==len(target)==len(pos)==2 and vel[0]==target[0]==0,'Lift movement/missing data'
    assert abs(vel[1])<=max_velocity and abs(target[1])<=max_target,'Rotation speed envelope'
    if not moving:assert vel[1]==target[1]==0,'Rotation not stopped'
    return dict(positions=pos,velocity=vel[1],target=target[1],amr=a,mechanism=m,motor=w)

def runtime(r,*,online,anchor=None):
    s=r['snapshot_safety'];b=r['snapshot_bms'];v=r['snapshot_velocity'];m=r['snapshot_mechanism'];rot=r['s_status']
    assert r['running'] and r['firmware_matches'] and not r['pe2_high']
    assert s['io_valid'] and not s['di_bits']&0xb0 and not s['estop'] and not s['blocked_directions']
    assert not s['bumper_front'] and not s['bumper_rear'] and not s['bms_offline']
    assert b['online'] and b['data_valid'] and not b['charging'] and b['pack_ma']>=0
    require_age(r['now_us'],b['sample_stamp'],b['sample_ttl'],'BMS')
    require_age(r['now_us'],s['stamp'],100000,'Safety')
    require_age(r['now_us'],rot['feedback']['sampled_at'],100000,'Rotation')
    assert v['converted'] and v['left']==v['right']==0
    assert m['lift']['state']==1 and not m['lift']['fault_code']
    assert rot['online']==online and not rot['output_fault']
    assert rot['drive_target']==rot['feedback']['velocity']==0
    assert rot['feedback']['stopped_confirmed'] and rot['feedback']['holding_verified']
    # ROS business id 2401 is translated by rotate_action_link to internal id 1
    # for the first external Goal after this boot; local boot HOME uses UINT_MAX.
    assert rot['action']['action_id']==rot['submission_id']==1 and rot['action']['result']==4 and rot['action']['reason']==3,'Not Agent-loss SAFETY terminal'
    request=r['s_action']['request']
    assert request['action_id']==1 and request['op']==1 and request['target']==270000000
    assert request['speed_limit']==30000000 and request['timeout_us']==20000000
    assert not rot['action']['homed'] and not rot['action']['position_valid']
    assert m['rotate']['state']==4 and m['rotate']['fault_code']==0x8003
    if anchor is not None:assert abs(rot['feedback']['position']-anchor)<=100000,'Rotation changed after offline hold'

def reconnect_states(latest,now,before):
    from lift_action_guard import require_fresh_states
    require_fresh_states(latest,now)
    d,s,m,b,y=[latest[k][1] for k in ('drive','safety','mechanism','battery','system')]
    assert s['data_valid'] and not s['di_bits']&0xb0 and s['safety_latches']==s['blocked_directions']==0
    assert d['velocity_valid'] and d['left_mm_s']==d['right_mm_s']==0
    assert m['lift_status_valid'] and m['lift_state']==1 and not m['lift_fault_code']
    assert m['rotate_status_valid'] and m['rotate_state']==4 and m['rotate_fault_code']==0x8003
    assert not m['rotate_homed'] and not m['rotate_valid']
    assert b['data_valid'] and b['bms_online'] and not b['charging'] and b['pack_ma']>=0
    assert y['agent_online'] and y['health_valid'] and not y['watchdog_unhealthy_count']
    assert y['accepted_commands']==before['accepted_commands']==0 and not y['rejected_commands']
    assert y['uptime_ms']>before['uptime_ms'] and y['reset_cause_bits']==before['reset_cause_bits']
    assert y['min_free_heap_bytes']>4096
