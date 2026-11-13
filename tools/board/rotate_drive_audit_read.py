"""Read node4 audit evidence through SWD; no halt, reset or memory writes.

Units follow local Kinco documentation and the project's corrected speed scale.
Configuration-limit compatibility is not physical speed/stop qualification.
"""

# Resolve both the grouped repository layout and flat exported tool bundles.
from pathlib import Path as _AMR_ToolPath
import sys as _AMR_tool_sys
_AMR_TOOLS_DIR = _AMR_ToolPath(__file__).resolve().parent
if (_AMR_TOOLS_DIR.parent / '_tool_entry.py').is_file():
    _AMR_TOOLS_DIR = _AMR_TOOLS_DIR.parent
if str(_AMR_TOOLS_DIR) not in _AMR_tool_sys.path:
    _AMR_tool_sys.path.insert(0, str(_AMR_TOOLS_DIR))

import argparse,hashlib,json,time
from pathlib import Path
from lift_drive_audit_read import layout,decode

LABELS=['vendor_id','product_code','revision','serial','mode_request_raw','mode_actual_raw',
        'max_profile_speed_raw','max_motor_speed_rpm','profile_velocity_raw',
        'profile_acceleration_raw','profile_deceleration_raw','quick_stop_deceleration_raw',
        'quick_stop_mode','shutdown_stop_mode','disable_operation_stop_mode','halt_mode',
        'fault_stop_mode','motion_profile_type','target_velocity_raw','actual_velocity_raw',
        'control_word','status_word','brake_accessory','brake_delay_ms']
EXPECTED=[(0x1018,1,4),(0x1018,2,4),(0x1018,3,4),(0x1018,4,4),
          (0x6060,0,1),(0x6061,0,1),(0x607f,0,4),(0x6080,0,2),(0x6081,0,4),
          (0x6083,0,4),(0x6084,0,4),(0x6085,0,4),(0x605a,0,2),(0x605b,0,2),
          (0x605c,0,2),(0x605d,0,2),(0x605e,0,2),(0x6086,0,2),
          (0x60ff,0,4),(0x606c,0,4),(0x6040,0,2),(0x6041,0,2),(0x6410,0x17,1),(0x6410,0x12,2)]

def decode_rotate(raw,description):
    result=decode(raw,description,LABELS)
    result['node_id']=raw[description['offsets']['node_id']]
    for row,(index,sub,size) in zip(result['samples'],EXPECTED):
        if (row['index'],row['subindex'],row['expected_size'])!=(index,sub,size):
            raise ValueError('Unexpected node4 audit schema')
    return result

def assess(audit):
    values={r['label']:r['raw_value'] for r in audit['samples'] if r['valid']}
    ratio=2312536/65536
    required={str(speed):dict(drive_rpm=speed*ratio/6,
        drive_velocity_raw=speed*ratio/6*17942) for speed in (30,70,100)}
    motor_cap=values.get('max_motor_speed_rpm')
    profile_cap=values.get('max_profile_speed_raw')
    compatible=None
    if motor_cap is not None and profile_cap is not None:
        compatible=motor_cap>0 and profile_cap>0 and motor_cap>=required['100']['drive_rpm'] and profile_cap>=required['100']['drive_velocity_raw']
    return dict(counts_per_tray_turn=2312536,counts_per_drive_rev=65536,
        velocity_units_per_rpm=17942,required=required,
        max_motor_speed_rpm=motor_cap,max_profile_speed_raw=profile_cap,
        max_profile_speed_rpm=profile_cap/17942 if profile_cap is not None else None,
        limits_compatible_with_100_deg_s=compatible,
        mode_is_profile_velocity=values.get('mode_request_raw')==3 and values.get('mode_actual_raw')==3,
        target_zero=values.get('target_velocity_raw')==0,
        actual_velocity_zero=values.get('actual_velocity_raw')==0,
        unsupported_or_invalid=[dict(label=r['label'],index=r['index'],subindex=r['subindex'],
            rc=r['rc'],abort=r['abort'],actual_size=r['actual_size']) for r in audit['samples'] if not r['valid']],
        ready_for_motion=False,
        notes=['Limits check alone does not qualify 100 deg/s, direction, dynamics or loaded holding',
               'Normal target-zero stopping uses the velocity path; 605A applies when controlword bit2 requests Quick Stop',
               '6083/6084 are post-startup values; existing initialization writes remain unchanged',
               'Acceleration raw values are retained; do not derive device-specific units from speed units'])

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--elf',type=Path,required=True);p.add_argument('--expected-hex',type=Path,required=True)
    p.add_argument('--out',type=Path,required=True);p.add_argument('--layout-only',action='store_true')
    args=p.parse_args()
    description,planned=layout(args.elf,args.expected_hex,symbol='s_rotate_audit',labels=LABELS)
    result=dict(elf_sha256=hashlib.sha256(args.elf.read_bytes()).hexdigest(),
        hex_sha256=hashlib.sha256(args.expected_hex.read_bytes()).hexdigest(),ready_for_motion=False)
    if args.layout_only:result['layout']=description
    else:
        from swd_readonly import readonly_session
        with readonly_session() as session:
            target=session.target
            for start,end in planned.segments():
                assert 0x08000000<=start<end<=0x08080000
                assert bytes(target.read_memory_block8(start,end-start))==bytes(planned.tobinarray(start=start,end=end-1)),'Board HEX mismatch'
            deadline=time.monotonic()+20
            while True:
                a=decode_rotate(bytes(target.read_memory_block8(description['address'],description['bytes'])),description)
                assert a['node_id']==4,'Audit node identity mismatch'
                assert target.is_running(),'Core stopped'
                if a['enabled'] and a['complete']:
                    b=decode_rotate(bytes(target.read_memory_block8(description['address'],description['bytes'])),description)
                    if a==b:break
                if time.monotonic()>=deadline:raise RuntimeError('Node4 audit incomplete; no reset or writes performed')
                time.sleep(.25)
            assert a['next']==len(LABELS) and all(row['completed'] for row in a['samples'])
            result.update(firmware_matches=True,core_running=target.is_running(),audit=a,
                valid_count=sum(row['valid'] for row in a['samples']),assessment=assess(a))
    args.out.parent.mkdir(parents=True,exist_ok=True)
    args.out.write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n',encoding='utf-8')
    print(json.dumps(result,ensure_ascii=False))
if __name__=='__main__':main()
