"""Pure host checks for extended Lift trials. Never sends commands."""

# Resolve both the grouped repository layout and flat exported tool bundles.
from pathlib import Path as _AMR_ToolPath
import sys as _AMR_tool_sys
_AMR_TOOLS_DIR = _AMR_ToolPath(__file__).resolve().parent
if (_AMR_TOOLS_DIR.parent / '_tool_entry.py').is_file():
    _AMR_TOOLS_DIR = _AMR_TOOLS_DIR.parent
if str(_AMR_TOOLS_DIR) not in _AMR_tool_sys.path:
    _AMR_tool_sys.path.insert(0, str(_AMR_TOOLS_DIR))

from copy import deepcopy
from lift_action_guard import require_fresh_states

def require(condition, detail):
    if not condition:
        raise AssertionError(detail)

def check_extended_states(latest, now, stationary=False, need_home=False,
                          active_id=None, feedback=None, height_bounds=(-1,67)):
    require_fresh_states(latest,now)
    d,s,m,b,y=[latest[key][1] for key in ('drive','safety','mechanism','battery','system')]
    require(s['data_valid'] and not s['safety_latches'] and not (s['di_bits']&0xb0),
            f"Safety inhibits trial: valid={s['data_valid']}, DI={s['di_bits']:#x}, latch={s['safety_latches']}")
    require(d['velocity_valid'] and d['left_mm_s']==d['right_mm_s']==0,'Wheels not stationary')
    require(m['lift_status_valid'],f"Lift status invalid: {m}")
    require(m['rotate_status_valid'],f"Rotation status invalid: {m}")
    require(m['rotate_state']==1,f"Rotation not stationary: state={m['rotate_state']}, position_valid={m['rotate_valid']}")
    require(not m['lift_fault_code'] and not m['rotate_fault_code'],
            f"Mechanism fault: lift={m['lift_fault_code']:#x}, rotation={m['rotate_fault_code']:#x}")
    require(m['limit_valid_bits']==3,f"Limit validity changed: {m['limit_valid_bits']:#x}")
    require(b['data_valid'] and b['bms_online'] and not b['charging'],'Battery unavailable or charging')
    require(y['agent_online'] and y['health_valid'] and not y['watchdog_unhealthy_count'],
            f"System unhealthy: agent={y['agent_online']}, valid={y['health_valid']}, watchdog={y['watchdog_unhealthy_count']}")
    if m['lift_valid']:
        require(height_bounds[0]<=m['lift_position_mm']<=height_bounds[1],'Lift outside bench envelope')
    if stationary:
        require(m['lift_state']==1,f"Lift not stationary: state={m['lift_state']}")
    if need_home:
        require(m['lift_homed'] and m['lift_valid'],'Valid HOME required')
    if active_id is not None and feedback:
        last=feedback[-1]
        if last['action_id']==active_id:
            require(now-last['at']<.7,'Action feedback stale')

def failure_details(exc, latest, now, active_id):
    """Freeze the failing state before cancellation callbacks replace it."""
    return dict(error=str(exc) or type(exc).__name__,exception_type=type(exc).__name__,
                active_action_id=active_id,
                state_ages={key:now-value[0] for key,value in latest.items()},
                states=deepcopy({key:value[1] for key,value in latest.items()}))
