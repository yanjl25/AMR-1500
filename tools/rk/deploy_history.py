"""Deploy only independent amr_recorder; never start an Agent or flash MCU."""

# Resolve both the grouped repository layout and flat exported tool bundles.
from pathlib import Path as _AMR_ToolPath
import sys as _AMR_tool_sys
_AMR_TOOLS_DIR = _AMR_ToolPath(__file__).resolve().parent
if (_AMR_TOOLS_DIR.parent / '_tool_entry.py').is_file():
    _AMR_TOOLS_DIR = _AMR_TOOLS_DIR.parent
if str(_AMR_TOOLS_DIR) not in _AMR_tool_sys.path:
    _AMR_tool_sys.path.insert(0, str(_AMR_TOOLS_DIR))

import argparse
import getpass
import hashlib
import json
from pathlib import Path
import shlex
import time
import paramiko

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--host',default='192.168.1.4');p.add_argument('--user',default='cat')
    p.add_argument('--known-hosts',type=Path,required=True)
    p.add_argument('--remote-root',default='/home/cat/amr-firmware-tools')
    p.add_argument('--vehicle-id',required=True)
    p.add_argument('--start',action='store_true',help='Start only amr_recorder after verified upload')
    p.add_argument('--release-bundle',type=Path,action='append',default=[],help='Add identity from a sealed firmware bundle')
    a=p.parse_args();source=_AMR_TOOLS_DIR.parent/'rk3576/recorder'
    release='recorder-'+time.strftime('%Y%m%d-%H%M%S')
    destination=a.remote_root+'/releases/'+release
    ssh=paramiko.SSHClient();ssh.load_host_keys(str(a.known_hosts));ssh.set_missing_host_key_policy(paramiko.RejectPolicy())
    ssh.connect(a.host,username=a.user,password=getpass.getpass('RK SSH password: '),timeout=8)
    def execute(command):
        _,out,err=ssh.exec_command(command,timeout=60);text=out.read().decode();error=err.read().decode()
        if out.channel.recv_exit_status():raise RuntimeError(error or text)
        return text
    try:
        execute('mkdir -p -- '+shlex.quote(destination))
        manifest={}
        releases=json.loads((source/'firmware-releases.json').read_text(encoding='utf-8'))
        if a.release_bundle:
            from ota_migration import verify
            for bundle in a.release_bundle:
                verify(bundle)
                record=json.loads((bundle/'交付清单.json').read_text(encoding='utf-8'))
                releases[f"{record['baseline_version']:08x}"]={
                    'source_commit':record['source_commit_declared'],'source_archive_sha256':record['files']['source.zip'],
                    'sdk_library_sha256':record['sdk_library_sha256'],'interface_version':record['ros_interface'],
                    'application_policy':record['application_policy'],'binary_sha256':record['files']['baseline/amr_firmware.bin'],
                    'build_configuration_sha256':record['files']['baseline/CMakeCache.txt'],'calibration_identity':None}
        with ssh.open_sftp() as sftp:
            for path in source.iterdir():
                if path.suffix not in ('.py','.yaml','.sh','.md','.json'):continue
                raw=json.dumps(releases,indent=2).encode() if path.name=='firmware-releases.json' else path.read_bytes().replace(b'\r\n',b'\n')
                manifest[path.name]=hashlib.sha256(raw).hexdigest()
                with sftp.open(destination+'/'+path.name,'wb') as f:f.write(raw)
            with sftp.open(destination+'/release-sha256.json','w') as f:f.write(json.dumps(manifest,indent=2))
            with sftp.open(destination+'/.env','w') as f:f.write('AMR_VEHICLE_ID='+a.vehicle_id+'\n')
        for name,digest in manifest.items():
            if execute('sha256sum -- '+shlex.quote(destination+'/'+name)).split()[0]!=digest:raise RuntimeError('Remote hash mismatch: '+name)
        start=a.remote_root+'/start-recorder.sh'
        script='#!/usr/bin/env bash\nset -euo pipefail\nexec bash '+shlex.quote(destination+'/amr-recorder.sh')+' "$@"\n'
        with ssh.open_sftp() as sftp:
            with sftp.open(start+'.new','w') as f:f.write(script)
        execute('chmod 700 '+shlex.quote(start+'.new')+' && mv -- '+shlex.quote(start+'.new')+' '+shlex.quote(start))
        print(json.dumps({'release':release,'files_verified':len(manifest),'launcher':start}))
        if a.start:print(execute('bash '+shlex.quote(start)+' start'))
    finally:ssh.close()

if __name__=='__main__':main()
