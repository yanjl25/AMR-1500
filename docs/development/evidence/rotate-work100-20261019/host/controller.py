"""Supervise one local-gated 100deg/s four-goal group. No reset/configuration writes."""
import argparse,hashlib,json,math,subprocess,sys,time
from pathlib import Path
here=Path(__file__).resolve().parent;fw=here.parents[1];root=fw.parent
sys.path.insert(0,str(fw/'tools'))
from rotate_runtime_read import capture
from rotate_startup_guard import check_center,check_udp,require_age
image=fw/'build/reconnect_fast_pc_20261019/amr_firmware.hex'
expected='3d977a64f9806a709287d4d7e2b87d4eaa6dadd9e3a28fd016a5cd38f1eda274'
out=root/'docs/rotate-action-captures/20261019/work100-01';agent='amr-light-agent'
container='amr-rotate-work100-20261019-01';ready=here/'ready.json';start=here/'start.json';status=here/'status.json'
def wpath(p):return '/mnt/'+p.drive[0].lower()+p.as_posix()[2:]
def run(args,timeout=15):
    p=subprocess.run(['wsl','-d','Ubuntu','-u','root','--',*args],capture_output=True,text=True,timeout=timeout)
    assert p.returncode==0,p.stdout+p.stderr
    return p.stdout.strip()
def read(path):
    for attempt in range(11):
        try:return json.loads(path.read_text(encoding='utf-8'))
        except (PermissionError,FileNotFoundError,json.JSONDecodeError):
            if attempt==10:raise
            time.sleep(.005)
def udp(moving=False,**limits):
    p=fw/'build/rotate_monitor_restore_20261019/udp-afternoon.log';assert 0<=time.time()-p.stat().st_mtime<2,'UDP stale'
    with p.open('rb') as f:f.seek(max(0,p.stat().st_size-16000));tail=f.read().decode(errors='replace')
    return check_udp(tail,moving,**limits)
def check_runtime(r):
    assert r['running'] and r['firmware_matches'] and not r['pe2_high']
    s=r['snapshot_safety'];b=r['snapshot_bms'];v=r['snapshot_velocity'];m=r['snapshot_mechanism'];rot=r['s_status']
    assert s['io_valid'] and s['sampled'] and not s['estop'] and not s['bumper_front'] and not s['bumper_rear'] and not s['bms_offline'] and not s['blocked_directions']
    assert b['online'] and b['data_valid'] and not b['charging'] and b['pack_ma']>=0
    require_age(r['now_us'],b['sample_stamp'],b['sample_ttl'],'BMS')
    require_age(r['now_us'],s['stamp'],100000,'Safety')
    require_age(r['now_us'],rot['feedback']['sampled_at'],100000,'Rotation')
    assert v['sampled'] and v['converted'] and v['left']==v['right']==0
    assert m['lift']['state']==m['rotate']['state']==1 and not m['lift']['fault_code'] and not m['rotate']['fault_code']
    assert not r['amr_lift_config']['action']['calibrated']
    assert rot['online'] and rot['motion_permitted'] and not rot['output_fault']
    assert rot['drive_target']==rot['feedback']['velocity']==0 and rot['feedback']['holding_verified'] and rot['feedback']['stopped_confirmed']
    assert rot['action']['homed'] and rot['action']['position_valid']
def main():
    p=argparse.ArgumentParser();p.add_argument('--run',action='store_true');args=p.parse_args()
    assert hashlib.sha256(image.read_bytes()).hexdigest()==expected
    if not args.run:
        capture(image.with_suffix('.elf'),image,layout_only=True)
        print('PASS: prepared only; hardware_access=false');return
    assert not any(p.exists() for p in (ready,start,status,out/'client.json',out/'controller.json')),'Fresh trial required'
    out.mkdir(parents=True,exist_ok=True)
    assert run(['docker','inspect',agent,'--format','{{.State.Running}}'])=='true','Keep current Agent session and valid HOME; do not reconnect here'
    run(['docker','cp',agent+':/tmp/disable_fastdds_shm.xml',wpath(here/'agent-profile.xml')])
    assert (here/'agent-profile.xml').read_bytes()==(fw/'tools/fastdds_udp_only.xml').read_bytes()
    initial=capture(image.with_suffix('.elf'),image);check_runtime(initial);check_center(initial);anchor=udp()[0]
    (out/'preflight.json').write_text(json.dumps(initial,indent=2),encoding='utf-8')
    scale=initial['amr_rotate_config']['scale']
    limits=dict(max_rotation_target=math.ceil(100000*60*scale['velocity_units_per_rpm']/scale['physical_units_per_rev'])+2,
        max_rotation_velocity=math.ceil(120000*60*scale['velocity_units_per_rpm']/scale['physical_units_per_rev']))
    process=None;passed=False;error=None;events=[];log=None
    def event(name,**fields):
        row=dict(event=name,wall_time=time.time(),**fields);events.append(row);print(json.dumps(row),flush=True)
    try:
        shell='source /opt/ros/humble/setup.bash; source /work/install/setup.bash; exec python3 -u /amr/firmware/build/rotate_work100_20261019_01/client.py --out /amr/docs/rotate-action-captures/20261019/work100-01/client.json --ready-file /amr/firmware/build/rotate_work100_20261019_01/ready.json --start-file /amr/firmware/build/rotate_work100_20261019_01/start.json --status-file /amr/firmware/build/rotate_work100_20261019_01/status.json'
        command=['wsl','-d','Ubuntu','-u','root','--','docker','run','--rm','--name',container,'--network','host','--ipc','host',
            '-e','ROS_DOMAIN_ID=0','-e','ROS_LOCALHOST_ONLY=0','-e','RMW_IMPLEMENTATION=rmw_fastrtps_cpp',
            '-e','FASTRTPS_DEFAULT_PROFILES_FILE=/amr/firmware/tools/fastdds_udp_only.xml',
            '-v','/tmp/amr_rotate_contract_ws_20261016:/work:ro','-v',wpath(root)+':/amr','--entrypoint','/bin/bash','amr-lift-ros-bench:humble','-lc',shell]
        log=(out/'client.log').open('w',encoding='utf-8')
        process=subprocess.Popen(command,stdout=log,stderr=subprocess.STDOUT,creationflags=subprocess.CREATE_NO_WINDOW)
        until=time.monotonic()+30
        while not status.exists() and time.monotonic()<until:
            udp();assert process.poll() is None,'Client failed before preflight';time.sleep(.1)
        assert status.exists(),'Client initial state deadline'
        event('client_preflight_ready',raw_speed_limits=limits)
        deadline=time.monotonic()+850;last_agent_check=0
        while process.poll() is None and time.monotonic()<deadline:
            packet=read(status);assert 0<=time.time()-packet['wall_time']<3,'Client heartbeat stale'
            assert packet['state']!='failed',packet
            positions=udp(moving=start.exists(),**limits)
            assert abs(positions[0]-anchor)<=321,'Lift position changed'
            if time.monotonic()-last_agent_check>1:
                assert run(['docker','inspect',agent,'--format','{{.State.Running}}'])=='true','Agent lost'
                last_agent_check=time.monotonic()
            time.sleep(.1)
        assert process.poll()==0,'Client failed/timeout'
        result=read(out/'client.json');assert result['passed'] and len(result['results'])==4
        final=capture(image.with_suffix('.elf'),image);check_runtime(final);udp()
        assert abs((final['s_status']['action']['position']+180000000)%360000000-180000000)<=3000000
        (out/'final-runtime.json').write_text(json.dumps(final,indent=2),encoding='utf-8')
        passed=True;event('angles_and_final_hold_passed',count=4)
    except BaseException as exc:
        error=type(exc).__name__+': '+str(exc);event('aborted_no_retry',error=error)
    finally:
        if not passed:
            try:run(['docker','kill',agent]);event('agent_stopped_after_abort')
            except BaseException as exc:event('agent_stop_failed_use_estop',error=str(exc))
            if process is not None and process.poll() is None:
                try:run(['docker','stop','-t','1',container])
                except BaseException as exc:event('client_stop_failed',error=str(exc))
        if log:log.close()
        (out/'controller.json').write_text(json.dumps(dict(passed=passed,error=error,events=events),ensure_ascii=False,indent=2)+'\n',encoding='utf-8')
    if not passed:raise SystemExit(1)
if __name__=='__main__':main()
