"""Expected physical ESTOP evidence, only for the explicit empty-load trial."""

# Resolve both the grouped repository layout and flat exported tool bundles.
from pathlib import Path as _AMR_ToolPath
import sys as _AMR_tool_sys
_AMR_TOOLS_DIR = _AMR_ToolPath(__file__).resolve().parent
if (_AMR_TOOLS_DIR.parent / '_tool_entry.py').is_file():
    _AMR_TOOLS_DIR = _AMR_TOOLS_DIR.parent
if str(_AMR_TOOLS_DIR) not in _AMR_tool_sys.path:
    _AMR_tool_sys.path.insert(0, str(_AMR_TOOLS_DIR))

from lift_action_guard import require_fresh_states

def check_estop_states(latest,now,active_id=None,feedback=None):
    require_fresh_states(latest,now)
    d,s,m,b,y=[latest[key][1] for key in ('drive','safety','mechanism','battery','system')]
    assert s['data_valid'] and not s['di_bits']&0x30,'Invalid safety or bumper input'
    assert s['safety_latches'] in (0,1),'Unexpected additional safety latch'
    assert d['velocity_valid'] and d['left_mm_s']==d['right_mm_s']==0,'Wheels not stationary'
    assert m['lift_status_valid'] and m['rotate_status_valid'],'Mechanism status invalid'
    assert m['rotate_state']==1 and not m['rotate_fault_code'],'Rotation not stationary/healthy'
    assert m['lift_fault_code'] in (0,0x8003),'Unexpected lift fault'
    assert m['limit_valid_bits']==3,'Invalid limits'
    if m['lift_valid']:
        assert -10<=m['lift_position_mm']<=82,'Lift outside endpoint bench envelope'
    assert b['data_valid'] and b['bms_online'] and not b['charging'],'Battery unavailable or charging'
    assert y['agent_online'] and y['health_valid'] and not y['watchdog_unhealthy_count'],'System unhealthy'
    if active_id is not None and feedback and feedback[-1]['action_id']==active_id:
        assert 0<=now-feedback[-1]['at']<.7,'Action feedback stale'

def observe_estop(latest,baseline_height,moving_seen,pressed_seen):
    """Require movement before the actual input edge; a latch alone is insufficient."""
    m=latest['mechanism'][1];s=latest['safety'][1]
    pressed=bool(s['di_bits']&0x80)
    if pressed and not pressed_seen:
        assert moving_seen,'ESTOP occurred before confirmed upward motion'
        assert s['di_bits']&3==0,'ESTOP must occur between endpoint switches'
    if not pressed:
        moving_seen=moving_seen or (m['lift_valid'] and m['lift_position_mm']>=baseline_height+1 and m['lift_state']==2)
    return moving_seen,pressed_seen or pressed

def check_estop_result(status,result,moving_seen,pressed_seen):
    assert moving_seen and pressed_seen,'Motion plus physical ESTOP input required'
    assert status==6 and result['outcome']==4 and result['reason']==3,'Expected safety ABORTED result'
    assert result['stopped_confirmed'] and result['holding_verified'],'Missing stop/hold evidence'
    assert not result['homed'] and not result['position_valid'],'Safety must invalidate origin'

def check_estop_hold(latest):
    s=latest['safety'][1];m=latest['mechanism'][1]
    assert s['di_bits']&0x80 and s['safety_latches']&1 and s['blocked_directions']==255,'Keep physical ESTOP held'
    assert m['lift_state']==4 and m['lift_fault_code']==0x8003,'Expected safety-stopped lift'
    assert not m['lift_homed'] and not m['lift_valid'],'Origin unexpectedly restored'
