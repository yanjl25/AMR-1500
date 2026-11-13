"""Host observation deadlines matched to actual STM32 topic periods.
MCU safety/feedback deadlines are independent and remain unchanged.
"""

# Resolve both the grouped repository layout and flat exported tool bundles.
from pathlib import Path as _AMR_ToolPath
import sys as _AMR_tool_sys
_AMR_TOOLS_DIR = _AMR_ToolPath(__file__).resolve().parent
if (_AMR_TOOLS_DIR.parent / '_tool_entry.py').is_file():
    _AMR_TOOLS_DIR = _AMR_TOOLS_DIR.parent
if str(_AMR_TOOLS_DIR) not in _AMR_tool_sys.path:
    _AMR_tool_sys.path.insert(0, str(_AMR_TOOLS_DIR))

STATE_TTL_SECONDS = {'drive': .5, 'safety': .5, 'mechanism': .5,
                     'battery': 1., 'system': 3.}

def require_fresh_states(latest, now):
    missing = sorted(set(STATE_TTL_SECONDS)-set(latest))
    if missing:
        raise AssertionError('Missing state topics: '+', '.join(missing))
    for name, ttl in STATE_TTL_SECONDS.items():
        age = now-latest[name][0]
        if not 0 <= age < ttl:
            raise AssertionError(f'Stale {name}: age={age:.3f}s, ttl={ttl:.3f}s')
