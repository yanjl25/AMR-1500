"""Pre-command readiness only. Never authorizes movement without a fresh click."""

# Resolve both the grouped repository layout and flat exported tool bundles.
from pathlib import Path as _AMR_ToolPath
import sys as _AMR_tool_sys
_AMR_TOOLS_DIR = _AMR_ToolPath(__file__).resolve().parent
if (_AMR_TOOLS_DIR.parent / '_tool_entry.py').is_file():
    _AMR_TOOLS_DIR = _AMR_TOOLS_DIR.parent
if str(_AMR_TOOLS_DIR) not in _AMR_tool_sys.path:
    _AMR_tool_sys.path.insert(0, str(_AMR_TOOLS_DIR))

import secrets

class IdleGate:
    def __init__(self,stable_seconds=2.):
        self.stable_seconds=stable_seconds
        self.token=secrets.token_hex(16)
        self.since=None
        self.was_valid=False

    def update(self,valid,now):
        if not valid:
            if self.was_valid:self.token=secrets.token_hex(16)
            self.since=None;self.was_valid=False
            return False
        self.was_valid=True
        if self.since is None:self.since=now
        return now-self.since>=self.stable_seconds

    def accepts(self,request,age,now):
        return (self.was_valid and self.since is not None and
                now-self.since>=self.stable_seconds and 0<=age<2 and
                request==dict(token=self.token,action='start'))
