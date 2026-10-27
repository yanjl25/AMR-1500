"""Pure guards for one empty-load physical-ESTOP trial."""
import re,sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'tools'))
from lift_action_guard import require_fresh_states

def states(latest,now,*,armed=False,stationary=False,transition=False):
    require_fresh_states(latest,now)
    d,s,m,b,y=[latest[k][1] for k in ('drive','safety','mechanism','battery','system')]
    assert s['data_valid'] and not s['di_bits']&0x30,'Bumper/invalid safety'
    assert d['velocity_valid'] and d['left_mm_s']==d['right_mm_s']==0,'Wheel movement'
    assert m['lift_status_valid'] and m['lift_state']==1 and not m['lift_fault_code'],'Lift movement/fault'
    assert m['rotate_status_valid'] and m['rotate_state'] in (1,2,3,4)
    assert m['rotate_fault_code'] in (0,0x8003),'Unexpected rotation fault'
    assert b['data_valid'] and b['bms_online'] and not b['charging'] and b['pack_ma']>=0,'Battery unsafe'
    assert y['agent_online'] and y['health_valid'] and not y['watchdog_unhealthy_count']
    assert y['accepted_commands']==0 and y['min_free_heap_bytes']>4096
    pressed=bool(s['di_bits']&0x80)
    if pressed:
        assert armed,'ESTOP before observed movement'
        assert s['safety_latches']==1 and s['blocked_directions']==255,'ESTOP latch missing/other latch'
        if stationary:assert m['rotate_state'] in (1,4),'Rotation not stopped'
    else:
        assert s['safety_latches']==0 and s['blocked_directions']==0,'Button released early or safety latched'
        if not transition:
            assert not m['rotate_fault_code'] and m['rotate_homed'] and m['rotate_valid'],'Reference invalid without ESTOP'
        if stationary:assert m['rotate_state']==1
    return pressed

def transition_allowed(latest,now,bad_at,bad_stamp):
    if bad_at is None:return False
    # Cross-topic callback order is not source-time order. Only wait for the
    # older safety sample, bounded to 150ms, while every other guard remains.
    assert 0<=now-bad_at<.15,'Invalid reference without matching ESTOP input'
    safety_stamp=latest['safety'][1]['uptime_ms']
    assert ((safety_stamp-bad_stamp)&0xffffffff)>=0x80000000,'Safety caught up without ESTOP'
    return True

def udp(tail,*,moving,max_velocity,max_target):
    lines=tail.splitlines();a=[x for x in lines if '[amr]' in x][-1]
    w=[x for x in lines if '[motor]' in x][-1];m=[x for x in lines if '[mech]' in x][-1]
    di=int(re.search(r'\bdi=([0-9a-fA-F]+)',a).group(1),16)
    assert not di&0x30 and 'wd_bad=0' in a and 'bms=1' in a
    pressed=bool(di&0x80);assert ('mv=0' if pressed else 'mv=1') in a
    assert moving or not pressed,'ESTOP before start'
    assert [int(v) for v in re.findall(r'\bvel=(-?\d+)',w)]==[0,0]
    vel=[int(v) for v in re.findall(r'\bvel=(-?\d+)',m)]
    target=[int(v) for v in re.findall(r'\btgt=(-?\d+)',m)]
    pos=[int(v) for v in re.findall(r'\bpos=(-?\d+)',m)]
    assert len(vel)==len(target)==len(pos)==2 and vel[0]==target[0]==0
    if moving:assert abs(vel[1])<=max_velocity and abs(target[1])<=max_target
    else:assert vel[1]==target[1]==0
    return dict(pressed=pressed,positions=pos,velocity=vel[1],target=target[1])
