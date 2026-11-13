"""Pure guards for the empty-load, 5 deg/s automatic center-HOME bench."""

# Resolve both the grouped repository layout and flat exported tool bundles.
from pathlib import Path as _AMR_ToolPath
import sys as _AMR_tool_sys
_AMR_TOOLS_DIR = _AMR_ToolPath(__file__).resolve().parent
if (_AMR_TOOLS_DIR.parent / '_tool_entry.py').is_file():
    _AMR_TOOLS_DIR = _AMR_TOOLS_DIR.parent
if str(_AMR_TOOLS_DIR) not in _AMR_tool_sys.path:
    _AMR_tool_sys.path.insert(0, str(_AMR_TOOLS_DIR))

import math,re
from lift_action_guard import require_fresh_states,STATE_TTL_SECONDS

def describe_streams(latest,counts,now):
    required=set(STATE_TTL_SECONDS)
    ages={name:round(now-value[0],6) for name,value in latest.items()}
    return dict(missing=sorted(required-set(latest)),received=sorted(latest),
        counts={name:int(counts.get(name,0)) for name in sorted(required)},ages_seconds=ages,
        stale=sorted(name for name in required&set(latest)
            if not 0<=now-latest[name][0]<STATE_TTL_SECONDS[name]))

def check_held_states(latest,now):
    """Read-only stream qualification; never treats held ESTOP as HOME success."""
    require_fresh_states(latest,now)
    s=latest['safety'][1];d=latest['drive'][1];m=latest['mechanism'][1]
    assert s['data_valid'] and s['di_bits']&0x80 and s['safety_latches']&1 and s['blocked_directions']==255,'Held ESTOP missing'
    assert d['velocity_valid'] and d['left_mm_s']==d['right_mm_s']==0,'Wheels not stationary'
    assert m['lift_status_valid'] and m['rotate_status_valid'] and m['lift_state']==m['rotate_state']==1,'Mechanism not stationary'
    assert not m['lift_fault_code'] and not m['rotate_fault_code'],'Mechanism fault'
    assert latest['system'][1]['agent_online'],'Agent offline'
    return True

def require_age(now,stamp,ttl,label):
    assert 0<ttl<0x80000000 and ((now-stamp)&0xffffffff)<ttl,label+' stale/future'

def validate_observer_activation(packet,token,age):
    assert token and packet==dict(token=token,action='observe'),'Observer activation nonce mismatch'
    assert 0<=age<2,'Observer activation stale/future'

def check_udp(tail,moving=False,*,max_rotation_velocity=900000,max_rotation_target=550000):
    lines=tail.splitlines()
    amr=[s for s in lines if '[amr]' in s][-1]
    di=int(re.search(r'\bdi=([0-9a-fA-F]+)',amr).group(1),16)
    assert not di&0xb0 and 'mv=1' in amr and 'wd_bad=0' in amr and 'bms=1' in amr,'Unsafe UDP state'
    motor=[s for s in lines if '[motor]' in s][-1]
    assert [int(v) for v in re.findall(r'\bvel=(-?\d+)',motor)]==[0,0],'Wheel movement'
    mech=[s for s in lines if '[mech]' in s][-1]
    vel=[int(v) for v in re.findall(r'\bvel=(-?\d+)',mech)]
    target=[int(v) for v in re.findall(r'\btgt=(-?\d+)',mech)]
    pos=[int(v) for v in re.findall(r'\bpos=(-?\d+)',mech)]
    assert len(vel)==len(target)==len(pos)==2 and vel[0]==target[0]==0,'Lift movement/missing feedback'
    if moving:
        assert abs(vel[1])<=max_rotation_velocity and abs(target[1])<=max_rotation_target,'Rotation raw speed outside reviewed envelope'
    else:assert vel[1]==target[1]==0,'Rotation not stationary'
    return pos

def check_states(latest,now,*,require_center=True):
    require_fresh_states(latest,now)
    d,s,m,b,y=[latest[k][1] for k in ('drive','safety','mechanism','battery','system')]
    assert s['data_valid'] and s['safety_latches']==0 and not s['di_bits']&0xb0,'Safety inhibits HOME'
    assert not s['blocked_directions']&0xc0,'Rotation direction inhibited'
    assert d['velocity_valid'] and d['left_mm_s']==d['right_mm_s']==0,'Wheels not stationary'
    assert m['lift_status_valid'] and m['lift_state']==1 and not m['lift_fault_code'],'Lift not stationary/healthy'
    assert m['rotate_status_valid'] and m['rotate_state'] in (1,2,3) and not m['rotate_fault_code'],'Rotation fault/state invalid'
    assert b['data_valid'] and b['bms_online'] and not b['charging'] and b['pack_ma']>=0,'Battery not ready/charging'
    assert y['agent_online'] and y['health_valid'] and y['watchdog_unhealthy_count']==0,'Agent or health invalid'
    assert y['accepted_commands']==0,'Unexpected chassis command'
    assert y['min_free_heap_bytes']>4096,'Heap margin too small'
    complete=m['rotate_state']==1 and m['rotate_homed'] and m['rotate_valid']
    if complete and require_center:
        assert abs(m['rotate_position_mrad'])<=53,'HOME final angle outside 3 deg'
    return complete

def check_position_states(latest,now,stationary=False):
    check_states(latest,now,require_center=False)
    m=latest['mechanism'][1]
    assert m['rotate_homed'] and m['rotate_valid'],'Position reference invalid'
    if stationary:assert m['rotate_state']==1,'Rotation not stationary'

def circular_error_mdeg(actual,target):
    return (actual-target+180000)%360000-180000

def mrad_to_mdeg(angle):return round(angle*180/math.pi)
def mdeg_to_mrad(angle):return round(angle*math.pi/180)

def position_route_mdeg(current,target):
    assert -359000<=target<=359000,'Target outside approved protocol range'
    ccw=(target-current)%360000
    if min(ccw,360000-ccw)<=3000:return 0
    if target>0:return ccw
    if target<0:return ccw-360000
    return ccw if ccw<=180000 else ccw-360000

class PositionProgress:
    """Use producer uptime_ms / 1000, never callback arrival time, for speed."""
    def __init__(self,angle,at,route,*,max_speed_mdeg_s=45000):
        assert 0<max_speed_mdeg_s<=120000,'Unreviewed position feedback speed limit'
        self.max_speed_mdeg_s=max_speed_mdeg_s
        self.angle=angle;self.at=at;self.route=route;self.travel=0;self.peak=0
    def observe(self,angle,at):
        # A queued DDS burst compresses callback arrival intervals. MCU sample
        # times preserve the actual measurement interval, including tick wrap.
        dt=(at-self.at)%(2**32/1000)
        if dt==0 and angle==self.angle:return
        assert 0<dt<.7,'Position feedback gap/future timestamp'
        step=circular_error_mdeg(angle,self.angle)
        assert abs(step)<=self.max_speed_mdeg_s*dt+2000,f'Position feedback speed/jump outside {self.max_speed_mdeg_s}mdeg/s envelope: step={step}mdeg dt={dt:.6f}s'
        self.travel+=step
        direction=1 if self.route>0 else -1 if self.route<0 else 0
        progress=direction*self.travel
        assert progress>=self.peak-2000,'Position movement reversed by more than 2deg'
        assert abs(self.travel)<=abs(self.route)+3000,'Position passed planned travel envelope'
        self.peak=max(self.peak,progress);self.angle=angle;self.at=at

def check_center(runtime):
    r=runtime['s_status'];a=runtime['s_action'];status=r['action']
    assert r['auto_home_started'] and r['online'] and r['motion_configured']
    assert status['action_id']==0xffffffff and status['result']==2 and status['reason']==0
    assert status['homed'] and status['position_valid'] and r['drive_target']==0
    assert r['feedback']['velocity']==0 and r['feedback']['stopped_confirmed'] and r['feedback']['holding_verified']
    assert a['have_entry'] and a['have_exit'],'Both sensor edges required'
    entry,exit,center=[r[k] for k in ('entry_encoder','exit_encoder','center_encoder')]
    assert exit>entry and center==entry+(exit-entry)//2,'Not the scanned window midpoint'
    assert abs(status['position'])<=3000000,'Final center error exceeds 3 deg'
    return dict(entry_udeg=entry,exit_udeg=exit,center_udeg=center,
                window_width_deg=(exit-entry)/1000000,final_error_deg=status['position']/1000000)
