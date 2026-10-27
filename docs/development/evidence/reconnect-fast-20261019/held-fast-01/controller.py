"""Held ESTOP, existing boot/reference, no commands: bounded reconnect diagnosis."""
import argparse,json,re,subprocess,sys,time
from pathlib import Path
here=Path(__file__).resolve().parent;fw=here.parents[1];root=fw.parent
sys.path.insert(0,str(fw/'tools'))
from rotate_runtime_read import capture
from rotate_startup_guard import require_age
out=root/'docs/rotate-action-captures/20261019/reconnect-fast-01';agent='amr-light-agent';name='amr-rotate-fast-reconnect-20261019-01'
image=fw/'build/reconnect_fast_pc_20261019/amr_firmware.hex'
def run(args,timeout=15):
    p=subprocess.run(['wsl','-d','Ubuntu','-u','root','--',*args],capture_output=True,text=True,timeout=timeout)
    assert p.returncode==0,p.stdout+p.stderr
    return p.stdout.strip()
def wpath(p):return '/mnt/'+p.drive[0].lower()+p.as_posix()[2:]
def save(name,value):(out/name).write_text(json.dumps(value,ensure_ascii=False,indent=2)+'\n',encoding='utf-8')
def check(r,online):
    s=r['snapshot_safety'];rot=r['s_status'];b=r['snapshot_bms'];v=r['snapshot_velocity'];m=r['snapshot_mechanism']
    assert r['running'] and r['firmware_matches'] and not r['pe2_high']
    assert s['io_valid'] and s['di_bits']&0x80 and not s['di_bits']&0x30 and s['estop'] and s['blocked_directions']==255 and not s['bms_offline']
    assert b['online'] and b['data_valid'] and not b['charging'] and b['pack_ma']>=0
    assert rot['online']==online and not rot['motion_permitted'] and not rot['auto_home_started']
    assert rot['drive_target']==rot['feedback']['velocity']==0 and rot['feedback']['stopped_confirmed'] and rot['feedback']['holding_verified']
    assert rot['action']['action_id']==0 and rot['action']['reason']==0
    assert not rot['action']['homed'] and not rot['action']['position_valid']
    assert v['left']==v['right']==0 and m['lift']['state']==1 and m['rotate']['state']==1
    require_age(r['now_us'],s['stamp'],100000,'Safety');require_age(r['now_us'],rot['feedback']['sampled_at'],100000,'Rotation')
    require_age(r['now_us'],b['sample_stamp'],b['sample_ttl'],'BMS')
def udp():
    p=fw/'build/rotate_monitor_restore_20261019/udp-afternoon.log';assert 0<=time.time()-p.stat().st_mtime<2
    with p.open('rb') as f:f.seek(max(0,p.stat().st_size-16000));lines=f.read().decode(errors='replace').splitlines()
    a=[x for x in lines if '[amr]' in x][-1];m=[x for x in lines if '[mech]' in x][-1];w=[x for x in lines if '[motor]' in x][-1]
    di=int(re.search(r'\bdi=([0-9a-fA-F]+)',a).group(1),16)
    assert di&0x80 and not di&0x30 and 'mv=0' in a and 'bms=1' in a and 'wd_bad=0' in a
    assert [int(x) for x in re.findall(r'\bvel=(-?\d+)',w)]==[0,0]
    assert [int(x) for x in re.findall(r'\bvel=(-?\d+)',m)]==[0,0]
    assert [int(x) for x in re.findall(r'\btgt=(-?\d+)',m)]==[0,0]
    positions=[int(x) for x in re.findall(r'\bpos=(-?\d+)',m)];assert len(positions)==2
    return dict(wall_time=time.time(),amr=a,mechanism=m,positions=positions)
def main():
    p=argparse.ArgumentParser();p.add_argument('--run',action='store_true');args=p.parse_args()
    if not args.run:print('Prepared only: no Agent, hardware or commands');return
    assert not any((out/name).exists() for name in ('before.json','observer.json','summary.json','online.json')) and not (here/'status.json').exists()
    out.mkdir(parents=True,exist_ok=True)
    assert run(['docker','inspect',agent,'--format','{{.State.Running}}'])=='false'
    before=capture(image.with_suffix('.elf'),image);check(before,False);save('before.json',before);anchor=udp()['positions']
    samples=[];passed=False;error=None;process=None;log=None;stopped=False;started=False;agent_started_at=None;agent_stopped_at=None
    try:
        run(['docker','cp',agent+':/tmp/disable_fastdds_shm.xml',wpath(here/'profile.xml')])
        assert (here/'profile.xml').read_bytes()==(fw/'tools/fastdds_udp_only.xml').read_bytes()
        agent_started_at=time.time();run(['docker','start',agent]);started=True;print(json.dumps(dict(event='agent_started',wall_time=agent_started_at)),flush=True)
        # Establish a genuine current session first, then restart Agent after
        # exactly a short gap. No MCU reset, publishers, Goals or Cancels.
        warm_deadline=time.monotonic()+90;warm=None
        while time.monotonic()<warm_deadline:
            udp();warm=capture(image.with_suffix('.elf'),image)
            if warm['s_status']['online']:
                check(warm,True);break
            check(warm,False);time.sleep(.2)
        assert warm is not None and warm['s_status']['online'],'Warmup session deadline'
        save('warmup-online.json',warm)
        run(['docker','kill',agent]);short_kill=time.time()
        print(json.dumps(dict(event='short_gap_killed',wall_time=short_kill)),flush=True)
        until=time.monotonic()+2
        while time.monotonic()<until:udp();time.sleep(.1)
        agent_started_at=time.time();run(['docker','start',agent])
        save('short-gap.json',dict(killed_at=short_kill,restarted_at=agent_started_at,gap_seconds=agent_started_at-short_kill))
        print(json.dumps(dict(event='short_gap_restarted',wall_time=agent_started_at)),flush=True)
        log=(out/'observer.log').open('w',encoding='utf-8')
        shell='source /opt/ros/humble/setup.bash; source /work/install/setup.bash; exec python3 -u /amr/firmware/build/reconnect_fast_20261019/observe.py'
        process=subprocess.Popen(['wsl','-d','Ubuntu','-u','root','--','docker','run','--rm','--name',name,'--network','host','--ipc','host',
            '-e','ROS_DOMAIN_ID=0','-e','ROS_LOCALHOST_ONLY=0','-e','RMW_IMPLEMENTATION=rmw_fastrtps_cpp',
            '-e','FASTRTPS_DEFAULT_PROFILES_FILE=/amr/firmware/tools/fastdds_udp_only.xml','-v','/tmp/amr_rotate_contract_ws_20261016:/work:ro',
            '-v',wpath(root)+':/amr','--entrypoint','/bin/bash','amr-lift-ros-bench:humble','-lc',shell],
            stdout=log,stderr=subprocess.STDOUT,creationflags=subprocess.CREATE_NO_WINDOW)
        deadline=time.monotonic()+115
        while process.poll() is None and time.monotonic()<deadline:
            row=udp();samples.append(row);assert all(abs(a-b)<=321 for a,b in zip(row['positions'],anchor));time.sleep(.2)
        assert process.poll()==0,'Observer failed or deadline'
        observer=json.loads((out/'observer.json').read_text(encoding='utf-8'))
        assert observer['passed'] and observer['first_state_seconds']<10,'Fast reconnect exceeded 10-second qualification bound'
        after=capture(image.with_suffix('.elf'),image);check(after,True);save('online.json',after)
        assert after['s_status']['action']['boot_generation']==before['s_status']['action']['boot_generation']
        assert after['s_status']['feedback']['position']==before['s_status']['feedback']['position']
        passed=True
    except BaseException as exc:error=type(exc).__name__+': '+str(exc)
    finally:
        try:
            if started:run(['docker','kill',agent]);agent_stopped_at=time.time()
            stopped=run(['docker','inspect',agent,'--format','{{.State.Running}}'])=='false'
            save('agent-log.json',dict(log=run(['docker','logs','--since','1792396037',agent])))
        except BaseException as exc:error=(error or '')+'; shutdown '+str(exc);passed=False
        if process is not None and process.poll() is None:
            try:run(['docker','stop','-t','1',name])
            except BaseException:pass
        if log:log.close()
        save('summary.json',dict(passed=passed,error=error,agent_stopped=stopped,no_commands=True,no_reset=True,agent_started_at=agent_started_at,agent_stopped_at=agent_stopped_at,samples=samples))
    print(json.dumps(dict(passed=passed,error=error,agent_stopped=stopped)))
    if not passed:raise SystemExit(1)
if __name__=='__main__':main()
