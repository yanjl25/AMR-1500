"""Fixed empty-load groups; constructing a plan cannot send a command."""

# Resolve both the grouped repository layout and flat exported tool bundles.
from pathlib import Path as _AMR_ToolPath
import sys as _AMR_tool_sys
_AMR_TOOLS_DIR = _AMR_ToolPath(__file__).resolve().parent
if (_AMR_TOOLS_DIR.parent / '_tool_entry.py').is_file():
    _AMR_TOOLS_DIR = _AMR_TOOLS_DIR.parent
if str(_AMR_TOOLS_DIR) not in _AMR_tool_sys.path:
    _AMR_tool_sys.path.insert(0, str(_AMR_TOOLS_DIR))

from dataclasses import dataclass

@dataclass(frozen=True)
class Step:
    target_mm: int
    speed_um_s: int
    home: bool = False
    cancel: bool = False
    timeout_ms: int = 60000
    hold_seconds: int = 1
    cancel_after_seconds: float = 1.0
    endpoint: bool = False
    physical_estop: bool = False
    agent_drop: bool = False

def plan(group):
    groups = {
        'limit-home': [Step(0,1000,home=True,timeout_ms=120000,hold_seconds=5)],
        'limit-agent-drop': [Step(0,1000,home=True,timeout_ms=120000,hold_seconds=1),
                             Step(72,10000,timeout_ms=12000,agent_drop=True)],
        'limit-estop': [Step(0,1000,home=True,timeout_ms=120000,hold_seconds=1),
                        Step(72,10000,timeout_ms=12000,hold_seconds=5,physical_estop=True)],
        'limit-roundtrip': [Step(0,1000,home=True,timeout_ms=120000,hold_seconds=1)]+
            [Step(target,10000,timeout_ms=120000,endpoint=True,
                  hold_seconds=5 if cycle==2 else 1) for cycle in range(3) for target in (72,0)],
        # Physical-height map verification. Pause after each point for ruler.
        'map-home': [Step(0,1000,home=True,timeout_ms=120000,hold_seconds=5)],
        'map35': [Step(35,1000,timeout_ms=120000,hold_seconds=5)],
        'map65': [Step(65,1000,timeout_ms=120000,hold_seconds=5)],
        'map-return35': [Step(35,1000,timeout_ms=120000,hold_seconds=5)],
        'map-resume65': [Step(0,1000,home=True,timeout_ms=120000,hold_seconds=5),
                         Step(65,1000,timeout_ms=120000,hold_seconds=5)],
        # Dedicated physical-height maximum-speed trial; HOME stays at 1mm/s.
        'map-speed10': [Step(0,1000,home=True,timeout_ms=120000,hold_seconds=5),
                        Step(10,1000,timeout_ms=120000),
                        Step(60,10000,hold_seconds=5),Step(10,10000,hold_seconds=5)],
        'map-cancel10': [Step(60,10000,cancel=True,hold_seconds=5,cancel_after_seconds=5.2)],
        # Leave the tray at 65mm so the operator can measure it before return.
        'travel': [Step(0,2000,home=True,timeout_ms=90000),Step(10,2000),
                   Step(35,2000),Step(65,2000,hold_seconds=5)],
        'travel-resume': [Step(0,2000,home=True,timeout_ms=90000),
                          Step(35,2000),Step(65,2000,hold_seconds=5)],
        'measure35': [Step(35,2000,hold_seconds=5)],
        'measure20': [Step(20,2000,hold_seconds=5)],
        'measure50': [Step(50,2000,hold_seconds=5)],
        'measure-home': [Step(0,2000,home=True,timeout_ms=90000,hold_seconds=5)],
        'speed5': [Step(10,2000),Step(60,5000),Step(10,5000,hold_seconds=5)],
        'speed10': [Step(60,10000),Step(10,10000,hold_seconds=5)],
        'mid-home': [Step(35,2000),Step(0,2000,home=True,timeout_ms=90000,hold_seconds=5)],
        'cancel5': [Step(60,5000,cancel=True,hold_seconds=5)],
        'cancel10': [Step(60,10000,cancel=True,hold_seconds=5)]}
    if group not in groups:
        raise ValueError('Unknown fixed commissioning group')
    steps = groups[group]
    for step in steps:
        maximum=72 if group.startswith('limit-') else 65
        if not 0 <= step.target_mm <= maximum or not 500 <= step.speed_um_s <= 10000:
            raise ValueError('Outside extended commissioning bounds')
        if step.home and (step.target_mm != 0 or step.cancel):
            raise ValueError('Invalid HOME')
        if step.endpoint and (step.home or step.cancel or step.target_mm not in (0,72)):
            raise ValueError('Invalid endpoint')
        if step.physical_estop and (step.home or step.cancel or step.endpoint or step.target_mm!=72):
            raise ValueError('Invalid physical ESTOP trial')
        if step.agent_drop and (step.home or step.cancel or step.endpoint or step.physical_estop or step.target_mm!=72):
            raise ValueError('Invalid Agent-drop trial')
    return steps

def check_result(step, status, result):
    if status != (5 if step.cancel else 4):
        raise AssertionError(f'Unexpected terminal status {status}')
    if result['reason'] or result['outcome'] != (3 if step.cancel else 2):
        raise AssertionError('Action terminal failure')
    if not all(result[key] for key in ('stopped_confirmed','holding_verified','homed','position_valid')):
        raise AssertionError('Missing home, position or stop/hold evidence')
    if not step.cancel and abs(result['final_height_um']-step.target_mm*1000) > (500 if step.home or step.endpoint else 10000):
        raise AssertionError('Final position outside acceptance tolerance')

def check_endpoint_limit(step,safety):
    if not step.endpoint:return
    expected=1 if step.target_mm==72 else 2
    if not safety['data_valid'] or safety['di_bits']&3 != expected:
        raise AssertionError('Endpoint result requires matching active limit')
