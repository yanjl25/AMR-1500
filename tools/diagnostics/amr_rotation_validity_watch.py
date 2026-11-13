#!/usr/bin/env python3
"""Read-only rotation validity trace. No publishers, services or recovery.

Captures received samples, not every MCU publication. First-false evidence is
chronological and non-atomic; callback reception time is not CAN wire time.
"""

# Resolve both the grouped repository layout and flat exported tool bundles.
from pathlib import Path as _AMR_ToolPath
import sys as _AMR_tool_sys
_AMR_TOOLS_DIR = _AMR_ToolPath(__file__).resolve().parent
if (_AMR_TOOLS_DIR.parent / '_tool_entry.py').is_file():
    _AMR_TOOLS_DIR = _AMR_TOOLS_DIR.parent
if str(_AMR_TOOLS_DIR) not in _AMR_tool_sys.path:
    _AMR_tool_sys.path.insert(0, str(_AMR_TOOLS_DIR))

import argparse
from collections import deque
from datetime import datetime,timezone
import json
from pathlib import Path
import time
from amr_debug_monitor import VersionGate

FIELDS=('rotate_velocity_valid','rotate_position_valid','rotate_zero_valid')


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--out',type=Path,required=True)
    p.add_argument('--seconds',type=float,default=1800)
    p.add_argument('--build-id',type=lambda x:int(x,0),default=0xc24a51ad)
    a=p.parse_args();first=a.out.with_suffix('.first-false.json')
    if a.out.exists() or first.exists() or not 1<=a.seconds<=7200:p.error('New outputs and duration1..7200 required')
    import rclpy
    from rclpy.qos import QoSProfile,ReliabilityPolicy,DurabilityPolicy
    from rosidl_runtime_py.convert import message_to_ordereddict
    from amr_msgs.msg import FirmwareDiagnostics,MechanismState,MechanismCommand
    from geometry_msgs.msg import Twist
    rclpy.init();n=rclpy.create_node('amr_rotation_validity_readonly')
    q=QoSProfile(depth=64,reliability=ReliabilityPolicy.BEST_EFFORT,durability=DurabilityPolicy.VOLATILE)
    gate=VersionGate(a.build_id);subs=[];recent=deque(maxlen=40);latest={};counts={};false_counts={k:0 for k in FIELDS}
    last_state=None;previous_flags=None;first_saved=False;stale=False;started=time.monotonic()
    a.out.parent.mkdir(parents=True,exist_ok=True)
    with a.out.open('x',encoding='utf-8') as f:
        def save(row):
            f.write(json.dumps(row,ensure_ascii=False)+'\n');f.flush()
        def subscribe_states():
            for topic,kind in [('/mechanism_state',MechanismState),('/mechanism_cmd',MechanismCommand),('/cmd_vel',Twist)]:
                subs.append(n.create_subscription(kind,topic,callback(topic),q))
        def callback(topic):
            def receive(msg):
                nonlocal last_state,previous_flags,first_saved,stale
                now=time.monotonic();data=message_to_ordereddict(msg)
                row=dict(event='sample',utc=datetime.now(timezone.utc).isoformat(),monotonic_s=now,topic=topic,message=data)
                counts[topic]=counts.get(topic,0)+1
                if topic=='/firmware_diagnostics':
                    valid=gate.accept(msg.interface_version,msg.build_id,msg.uptime_ms,now)
                    row['identity_fresh']=valid
                    if valid and not subs:subscribe_states()
                elif not gate.fresh(now):return
                save(row);latest[topic]=row
                if topic!='/mechanism_state':return
                last_state=now;stale=False;flags={k:data[k] for k in FIELDS}
                for k in FIELDS:false_counts[k]+=not flags[k]
                if flags!=previous_flags:
                    save(dict(event='validity_transition',monotonic_s=now,flags=flags))
                    previous_flags=flags
                if not all(flags.values()) and not first_saved:
                    evidence=dict(event='first_false_received',failed_fields=[k for k in FIELDS if not flags[k]],
                        sample=row,preceding_states=list(recent),latest=latest,
                        atomic=False,scope='read_only_received_samples_not_causal_proof')
                    with first.open('x',encoding='utf-8') as out:json.dump(evidence,out,ensure_ascii=False,indent=2)
                    first_saved=True
                    print(json.dumps(dict(event='first_false',fields=evidence['failed_fields'],out=str(first))),flush=True)
                recent.append(row)
            return receive
        diagnostic=n.create_subscription(FirmwareDiagnostics,'/firmware_diagnostics',callback('/firmware_diagnostics'),q)
        save(dict(event='started',build_id=hex(a.build_id),fields=FIELDS,seconds=a.seconds,publishes_commands=False))
        print('Read-only rotation validity watch started; no motion publisher',flush=True)
        try:
            while rclpy.ok() and time.monotonic()-started<a.seconds:
                rclpy.spin_once(n,timeout_sec=.05)
                if not stale and last_state is not None and (time.monotonic()-last_state>.5 or not gate.fresh(time.monotonic())):
                    save(dict(event='state_or_identity_stale',monotonic_s=time.monotonic()));stale=True
        finally:
            save(dict(event='ended',counts=counts,false_counts=false_counts,first_saved=first_saved))
            n.destroy_node();rclpy.shutdown()


if __name__=='__main__':main()
