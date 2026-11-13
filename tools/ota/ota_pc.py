"""PC OTA CLI through SSH and the independent amr_ota container. No passwords."""

# Resolve both the grouped repository layout and flat exported tool bundles.
from pathlib import Path as _AMR_ToolPath
import sys as _AMR_tool_sys
_AMR_TOOLS_DIR = _AMR_ToolPath(__file__).resolve().parent
if (_AMR_TOOLS_DIR.parent / '_tool_entry.py').is_file():
    _AMR_TOOLS_DIR = _AMR_TOOLS_DIR.parent
if str(_AMR_TOOLS_DIR) not in _AMR_tool_sys.path:
    _AMR_tool_sys.path.insert(0, str(_AMR_TOOLS_DIR))

import argparse
from contextlib import nullcontext
import json
import os
from pathlib import Path
import re
import shlex
import subprocess
import time

import ota_package
from ota_tcp import CONTROL_TIMEOUT_S

# Outer SSH wait includes authentication, stdin and the local control RPC.
SSH_TIMEOUT_S = CONTROL_TIMEOUT_S + 60


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--rk', required=True, help='SSH target, e.g. neardi@192.168.2.65')
    parser.add_argument('--interactive-auth', action='store_true', help='Allow local SSH password prompt; never stores credentials')
    parser.add_argument('--container', default='amr_ota')
    parser.add_argument('command', choices=['query', 'status', 'enter', 'exit', 'maintenance-status', 'transfer', 'stage', 'abort', 'reboot'])
    parser.add_argument('--package', type=Path)
    parser.add_argument('--task')
    parser.add_argument('--sha256')
    parser.add_argument('--unsigned-lab', action='store_true')
    parser.add_argument('--events', type=Path, help='Exclusive-create PC JSONL for the read-only SWD observer; never retries')
    args = parser.parse_args()
    if not re.fullmatch(r'[a-zA-Z0-9_][a-zA-Z0-9_.@:-]*', args.rk):
        parser.error('Invalid SSH target')
    if not re.fullmatch(r'[a-zA-Z0-9][a-zA-Z0-9_.-]*', args.container):
        parser.error('Invalid container name')
    command = ['docker', 'exec', '-i', '--user', '1000:1000', args.container,
               'python3', '/opt/amr_ota/ota_tcp.py', 'call', args.command]
    data = None
    if args.command == 'transfer':
        if not args.package or not args.unsigned_lab:
            parser.error('transfer requires --package --unsigned-lab')
        if args.package.stat().st_size > ota_package.APP_SIZE + 64:
            parser.error('Package too large')
        with args.package.open('rb') as stream:
            data = stream.read(ota_package.APP_SIZE + 65)
        ota_package.inspect(data)
        command.extend(['--stdin', '--unsigned-lab'])
    elif args.command in ('status', 'stage', 'abort', 'reboot'):
        if not args.task:
            parser.error('Task ID required')
        command.extend(['--task', args.task])
        if args.command != 'status':
            if not args.sha256:
                parser.error('Explicit package SHA256 required')
            command.extend(['--sha256', args.sha256])
    # SSH uses a remote shell: quote each remote argument, never interpolate raw
    # task IDs/filenames/container names into a shell command.
    if args.events:
        args.events.parent.mkdir(parents=True, exist_ok=True)
    began = time.monotonic()
    with (args.events.open('x', encoding='utf-8') if args.events else nullcontext(None)) as events:
        def record(event, **values):
            if events:
                events.write(json.dumps(dict(event=event,command=args.command,
                    elapsed_s=time.monotonic()-began,utc_ns=time.time_ns(),**values))+'\n')
                events.flush(); os.fsync(events.fileno())
        record('command_started')
        try:
            result = subprocess.run(['ssh', '-o', 'BatchMode=no' if args.interactive_auth else 'BatchMode=yes', '--', args.rk,
                                     shlex.join(command)], input=data, timeout=SSH_TIMEOUT_S)
        except BaseException as error:
            record('command_failed',error=str(error)); raise
        record('PASS_command' if result.returncode==0 else 'command_failed',exit=result.returncode)
    raise SystemExit(result.returncode)


if __name__ == '__main__':
    main()
