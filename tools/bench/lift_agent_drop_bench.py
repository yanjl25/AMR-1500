"""File handoff and independent UDP evidence for one Lift Agent-loss trial."""

# Resolve both the grouped repository layout and flat exported tool bundles.
from pathlib import Path as _AMR_ToolPath
import sys as _AMR_tool_sys
_AMR_TOOLS_DIR = _AMR_ToolPath(__file__).resolve().parent
if (_AMR_TOOLS_DIR.parent / '_tool_entry.py').is_file():
    _AMR_TOOLS_DIR = _AMR_TOOLS_DIR.parent
if str(_AMR_TOOLS_DIR) not in _AMR_tool_sys.path:
    _AMR_tool_sys.path.insert(0, str(_AMR_TOOLS_DIR))

import argparse,json,re,secrets,subprocess,time
from pathlib import Path
from raised_agent_drop_controller import offline_check

def read_status(path):
    for attempt in range(3):
        try:return json.loads(Path(path).read_text(encoding='utf-8'))
        except (FileNotFoundError,json.JSONDecodeError):
            if attempt==2:raise
            time.sleep(.005)

def read_armed(path,now=None):
    status=read_status(path)
    age=(time.monotonic() if now is None else now)-status['monotonic']
    assert status['state']=='armed' and 0<=age<=2,'Drop controller not armed/fresh'
    assert len(status['trial_token'])==32,'Invalid controller token'
    return status

def check_midtravel(states):
    m=states['mechanism'];s=states['safety']
    assert s['data_valid'] and s['di_bits']==4 and not s['safety_latches'],'Safety changed before handoff'
    assert m['lift_valid'] and m['lift_homed'] and m['lift_state']==2,'Lift not moving with valid origin'
    assert 15<=m['lift_position_mm']<=45 and m['limit_bits']==0,'Drop requires midtravel evidence'
    assert not m['lift_fault_code'] and m['rotate_state']==1,'Unexpected mechanism condition'

def validate_request(request,status,now):
    assert request['kind']=='lift_drop_requested' and request['trial_token']==status['trial_token'],'Wrong trial request'
    assert 0<=now-request['monotonic']<=2,'Stale drop request'
    assert request['action_id']>0 and len(request['goal_uuid'])==16,'Missing active goal identity'
    check_midtravel(request['states'])

def check_offline_udp(text):
    checks=offline_check(text)
    lines=[line for line in text.splitlines() if '[mech]' in line][-5:]
    positions=[int(re.findall(r'\bpos=(-?\d+)',line)[0]) for line in lines]
    amr=[line for line in text.splitlines() if '[amr]' in line]
    checks['lift_encoder_stable']=len(positions)==5 and max(positions)-min(positions)<=124
    checks['no_physical_estop_or_bumper']=len(amr)>=5 and all(re.search(r'\bdi=04\b',line) for line in amr)
    checks['healthy_offline']=len(amr)>=5 and all('wd_bad=0' in line and 'bms=1' in line for line in amr)
    return checks

def main():
    p=argparse.ArgumentParser(description=__doc__)
    for name in ('drop-file','controller-file','udp-log','out'):p.add_argument('--'+name,type=Path,required=True)
    args=p.parse_args()
    assert not any(path.exists() for path in (args.drop_file,args.controller_file,args.out)),'Fresh trial files required'
    def docker(*command):
        return subprocess.run(['docker',*command],check=True,text=True,capture_output=True,timeout=10).stdout.strip()
    assert docker('inspect','--format','{{.State.Running}}','amr-light-agent')=='true'
    assert args.udp_log.is_file() and time.time()-args.udp_log.stat().st_mtime<3,'UDP listener stale'
    token=secrets.token_hex(16)
    def status(state,**fields):
        row=dict(state=state,trial_token=token,monotonic=time.monotonic(),**fields)
        tmp=args.controller_file.with_suffix('.tmp');tmp.write_text(json.dumps(row),encoding='utf-8');tmp.replace(args.controller_file)
        return row
    armed=status('armed');print('ARMED: Lift Agent-drop controller; no action until fresh matching request',flush=True)
    try:
        deadline=time.monotonic()+900;heartbeat=0
        while not args.drop_file.exists():
            assert time.monotonic()<deadline,'Idle timeout; Agent unchanged'
            if time.monotonic()-heartbeat>=.4:armed=status('armed');heartbeat=time.monotonic()
            time.sleep(.01)
        request=json.loads(args.drop_file.read_text(encoding='utf-8'))
        validate_request(request,armed,time.monotonic())
        assert time.time()-args.udp_log.stat().st_mtime<3,'UDP stream stale at drop'
        offset=args.udp_log.stat().st_size;began=time.monotonic()
        response=docker('kill','amr-light-agent')
        state=json.loads(docker('inspect','--format','{{json .State}}','amr-light-agent'))
        assert not state['Running'],'Agent still running'
        exited=time.monotonic();status('dropped',agent_exit_observed_at=exited)
        print('AGENT EXITED: independent UDP capture for 8 seconds; no restart',flush=True)
        time.sleep(8)
        with args.udp_log.open('rb') as stream:stream.seek(offset);udp=stream.read().decode('utf-8',errors='replace')
        args.out.with_suffix('.udp.txt').write_text(udp,encoding='utf-8')
        checks=check_offline_udp(udp)
        result=dict(request=request,kill_started_at=began,agent_exit_observed_at=exited,docker_state=state,
            docker_response=response,checks=checks,passed=all(checks.values()),
            limitation='UDP about 1Hz; exact stop latency not measured. Goal deadline remains a backup; runtime reason/online require separate SWD proof.')
        args.out.write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n',encoding='utf-8')
        status('finished' if result['passed'] else 'failed')
        assert result['passed'],'Independent offline stop evidence failed; no retry/restart'
        print('PASS: offline axes zero and encoder stable; Agent remains stopped',flush=True)
    except Exception as exc:status('failed',error=str(exc));raise

if __name__=='__main__':main()
