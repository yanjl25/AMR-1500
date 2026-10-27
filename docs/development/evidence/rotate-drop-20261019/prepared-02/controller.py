"""Independent loss supervisor. No MCU writes; no Goal/Cancel on reconnect."""
import argparse,hashlib,json,math,subprocess,sys,time
from pathlib import Path
here=Path(__file__).resolve().parent;fw=here.parents[1];root=fw.parent
sys.path.insert(0,str(fw/'tools'))
from rotate_runtime_read import capture
from rotate_startup_guard import check_center
from rotate_drop_guard import udp as parse_udp,runtime,preflight_runtime,forward_raw_motion
from lift_jog_controller import publish_gate
image=fw/'build/hold_clock_pc_20261019/amr_firmware.hex'
expected='6e09b599877568e2c76fbd5df5ffede552051bca9b1f174ebf718a57889e53e8'
out=root/'docs/rotate-action-captures/20261019/drop-02';agent='amr-light-agent'
client_name='amr-rotate-drop-20261019-02';reconnect_name='amr-rotate-drop-reconnect-20261019-02'
ready=here/'ready.json';start=here/'start.json';status=here/'status.json';drop=here/'drop.json'
def wpath(p):return '/mnt/'+p.drive[0].lower()+p.as_posix()[2:]
def run(args,timeout=15):
    p=subprocess.run(['wsl','-d','Ubuntu','-u','root','--',*args],capture_output=True,text=True,timeout=timeout)
    assert p.returncode==0,p.stdout+p.stderr
    return p.stdout.strip()
def read(p):
    for attempt in range(11):
        try:return json.loads(p.read_text(encoding='utf-8'))
        except (PermissionError,FileNotFoundError,json.JSONDecodeError):
            if attempt==10:raise
            time.sleep(.005)
def save(name,value):(out/name).write_text(json.dumps(value,ensure_ascii=False,indent=2)+'\n',encoding='utf-8')
def running():return run(['docker','inspect',agent,'--format','{{.State.Running}}'])=='true'
def udp(moving=False,**limits):
    p=fw/'build/rotate_monitor_restore_20261019/udp-afternoon.log'
    assert 0<=time.time()-p.stat().st_mtime<2,'UDP stale'
    with p.open('rb') as f:f.seek(max(0,p.stat().st_size-16000));tail=f.read().decode(errors='replace')
    return parse_udp(tail,moving=moving,**limits)
def spawn(script,container,log,extra=''):
    shell='source /opt/ros/humble/setup.bash; source /work/install/setup.bash; exec python3 -u /amr/firmware/build/rotate_drop_20261019_02/'+script+' '+extra
    return subprocess.Popen(['wsl','-d','Ubuntu','-u','root','--','docker','run','--rm','--name',container,
        '--network','host','--ipc','host','-e','ROS_DOMAIN_ID=0','-e','ROS_LOCALHOST_ONLY=0','-e','RMW_IMPLEMENTATION=rmw_fastrtps_cpp',
        '-e','FASTRTPS_DEFAULT_PROFILES_FILE=/amr/firmware/tools/fastdds_udp_only.xml',
        '-v','/tmp/amr_rotate_contract_ws_20261016:/work:ro','-v',wpath(root)+':/amr','--entrypoint','/bin/bash',
        'amr-lift-ros-bench:humble','-lc',shell],stdout=log,stderr=subprocess.STDOUT,creationflags=subprocess.CREATE_NO_WINDOW)
def main():
    p=argparse.ArgumentParser();p.add_argument('--run',action='store_true');args=p.parse_args()
    assert hashlib.sha256(image.read_bytes()).hexdigest()==expected
    if not args.run:
        capture(image.with_suffix('.elf'),image,layout_only=True);print('PASS: prepared only, hardware_access=false');return
    assert not any(x.exists() for x in (ready,start,status,drop,out/'controller.json',out/'client.json')),'Fresh trial required'
    out.mkdir(parents=True,exist_ok=True)
    assert running(),'Same valid HOME session required; never connect Agent here'
    run(['docker','cp',agent+':/tmp/disable_fastdds_shm.xml',wpath(here/'agent-profile.xml')])
    assert (here/'agent-profile.xml').read_bytes()==(fw/'tools/fastdds_udp_only.xml').read_bytes()
    initial=capture(image.with_suffix('.elf'),image);check_center(initial)
    preflight_runtime(initial);save('preflight.json',initial);anchor=udp()['positions'][0]
    scale=initial['amr_rotate_config']['scale'];positive_sign=scale['positive_drive_sign'];assert positive_sign in (-1,1)
    limits=dict(max_target=math.ceil(30000*60*scale['velocity_units_per_rpm']/scale['physical_units_per_rev'])+2,
        max_velocity=math.ceil(45000*60*scale['velocity_units_per_rpm']/scale['physical_units_per_rev']))
    events=[];samples=[];passed=False;error=None;process=None;reader=None;logs=[];handed=False
    def event(name,**fields):
        row=dict(event=name,wall_time=time.time(),**fields);events.append(row);print(json.dumps(row),flush=True)
    try:
        log=(out/'client.log').open('w',encoding='utf-8');logs.append(log)
        extra=' '.join('--'+k+' /amr/'+str(v.relative_to(root)).replace('\\','/') for k,v in
            [('out',out/'client.json'),('ready-file',ready),('start-file',start),('status-file',status),('drop-file',drop)])
        process=spawn('client.py',client_name,log,extra)
        deadline=time.monotonic()+30
        while not status.exists() and time.monotonic()<deadline:
            udp();assert process.poll() is None;time.sleep(.1)
        assert status.exists(),'Client preflight missing'
        event('client_ready_waiting_local_click');deadline=time.monotonic()+650;active=None;last_check=0;raw_motion_seen=False
        while not drop.exists() and time.monotonic()<deadline:
            packet=read(status);assert 0<=time.time()-packet['wall_time']<3 and packet['state']!='failed',packet
            if packet['state']=='running' and active is None:active=time.monotonic()
            if active is not None:assert time.monotonic()-active<7,'Independent handoff deadline'
            row=udp(moving=start.exists(),**limits);assert abs(row['positions'][0]-anchor)<=321
            if start.exists() and forward_raw_motion(row,positive_sign):raw_motion_seen=True
            assert process.poll() is None,'Client exited without handoff'
            if time.monotonic()-last_check>1:assert running(),'Agent lost before planned trigger';last_check=time.monotonic()
            time.sleep(.05)
        assert drop.exists(),'Local start/handoff timeout'
        request=read(drop);gate=read(ready)
        assert request['token']==gate['token'] and request['action']=='kill_agent' and request['action_id']==2401
        assert 0<=time.time()-request['wall_time']<1 and 5000<=request['travel_mdeg']<=100000
        assert start.exists() and read(start)==dict(token=gate['token'],action='start')
        current=udp(moving=True,**limits)
        assert raw_motion_seen and forward_raw_motion(current,positive_sign),'No independent live rotation at loss trigger'
        assert abs(current['positions'][0]-anchor)<=321
        save('handoff.json',request);handed=True;event('handoff_verified',travel_mdeg=request['travel_mdeg'])
        run(['docker','kill',agent]);assert not running();event('agent_killed')
        process.wait(timeout=5);assert process.returncode==0
        client=read(out/'client.json');assert client['passed'] and client['handoff']
        assert not any('cancel' in e['event'] and e['event']!='handoff_no_cancel' for e in client['events'])
        # Client has exited before any reconnect; no old ActionClient survives.
        publish_gate(ready,dict(state='holding',token=gate['token'],detail='Agent已终止，正在独立观察停车与位置保持'))
        deadline=time.monotonic()+8;zero_at=None;stable_at=None;stable_pos=None
        while time.monotonic()<deadline or (stable_at is not None and time.monotonic()-stable_at<5):
            row=udp(moving=True,**limits);row['wall_time']=time.time();samples.append(row)
            assert abs(row['positions'][0]-anchor)<=321
            zero=row['velocity']==row['target']==0
            if zero:
                if zero_at is None:
                    zero_at=time.time();event('independent_udp_zero',since_accept_seconds=zero_at-request['accepted_wall'])
                    assert zero_at-request['accepted_wall']<15,'Zero not clearly earlier than 20s Goal timeout'
                if stable_at is None:stable_at=time.monotonic();stable_pos=row['positions']
                assert all(abs(a-b)<=321 for a,b in zip(row['positions'],stable_pos)),'Position drift after loss'
                if time.monotonic()-stable_at>=5:break
            else:
                assert zero_at is None,'Restarted motion after zero';assert time.monotonic()<deadline,'Agent loss stop deadline'
            time.sleep(.1)
        assert zero_at is not None and stable_at is not None and time.monotonic()-stable_at>=5
        offline=capture(image.with_suffix('.elf'),image);save('offline-runtime.json',offline);runtime(offline,online=False)
        save('offline.json',dict(passed=True,agent_stopped=not running(),samples=samples,events=events))
        assert not running() and process.poll()==0
        run(['docker','start',agent]);event('agent_restarted_readonly')
        log=(out/'reconnect.log').open('w',encoding='utf-8');logs.append(log);reader=spawn('reconnect.py',reconnect_name,log)
        deadline=time.monotonic()+50;position=offline['s_status']['feedback']['position']
        while reader.poll() is None and time.monotonic()<deadline:
            row=udp(**limits);assert all(abs(a-b)<=321 for a,b in zip(row['positions'],stable_pos))
            time.sleep(.2)
        assert reader.poll()==0,'Reconnect observation failed/timeout'
        assert read(out/'reconnect.json')['passed']
        final=capture(image.with_suffix('.elf'),image);save('reconnected-runtime.json',final);runtime(final,online=True,anchor=position)
        assert final['s_status']['action']['boot_generation']==offline['s_status']['action']['boot_generation']
        assert ((final['now_us']-offline['now_us'])&0xffffffff)<60000000,'MCU clock continuity'
        passed=True;event('loss_safety_stop_and_reconnect_no_resume_passed')
        publish_gate(ready,dict(state='done',token=gate['token'],detail='失联停车、重连15秒不恢复运动遥测通过；等待现场确认'))
    except BaseException as exc:
        error=type(exc).__name__+': '+str(exc);event('aborted_no_retry',error=error)
        publish_gate(ready,dict(state='aborted',token='',detail=error+'；请按物理急停'))
    finally:
        if not passed:
            try:run(['docker','kill',agent]) if running() else None;event('agent_stopped_after_abort')
            except BaseException as exc:event('agent_stop_failed_use_estop',error=str(exc))
        for child,name in ((process,client_name),(reader,reconnect_name)):
            if child is not None and child.poll() is None:
                try:run(['docker','stop','-t','1',name])
                except BaseException as exc:event('client_stop_failed',error=str(exc))
        for log in logs:log.close()
        save('controller.json',dict(passed=passed,error=error,handoff=handed,events=events))
    if not passed:raise SystemExit(1)
if __name__=='__main__':main()
