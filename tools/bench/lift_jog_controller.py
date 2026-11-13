"""Reviewed single-shot lift jog: attach without halt/reset; write only its mailbox.
Default is observation. --run requires fresh ROS guards and a nonce-bound local
button request. MCU independently enforces direction, travel, profile duration
and 300ms TTL. Explicit --profile must match the loaded bench image.
No CAN/SDO/GPIO/configuration/holding writes, no Action goals or ROS publishers.
"""

# Resolve both the grouped repository layout and flat exported tool bundles.
from pathlib import Path as _AMR_ToolPath
import sys as _AMR_tool_sys
_AMR_TOOLS_DIR = _AMR_ToolPath(__file__).resolve().parent
if (_AMR_TOOLS_DIR.parent / '_tool_entry.py').is_file():
    _AMR_TOOLS_DIR = _AMR_TOOLS_DIR.parent
if str(_AMR_TOOLS_DIR) not in _AMR_tool_sys.path:
    _AMR_tool_sys.path.insert(0, str(_AMR_TOOLS_DIR))

import argparse,json,secrets,struct,time
from contextlib import contextmanager
from pathlib import Path

VIEW=['version','cookie','now_us','phase','reason','ready','attempted','sequence',
      'desired_target','position','velocity','target','start_position','stop_position',
      'hold_min','hold_max','submitted_target','output_rc','stopped','powered_hold_observed',
      'flags','trace_count','trace_dropped']
SIGNED=set(VIEW[8:18])

def publish_gate(path,packet):
    # Windows readers can prevent rename even with delete sharing. A partial
    # JSON read disables the UI; only complete, fresh, nonce-matched JSON starts.
    path.parent.mkdir(parents=True,exist_ok=True)
    path.write_text(json.dumps(packet),encoding='utf-8')

def definitions(elf_path,hex_path):
    # Reuse offline ELF/HEX payload validation, including declared section gaps.
    from lift_drive_audit_read import layout
    from elftools.elf.elffile import ELFFile
    _,planned=layout(elf_path,hex_path)
    with elf_path.open('rb') as source:
        elf=ELFFile(source);symbols=elf.get_section_by_name('.symtab')
        def symbol(name):
            row=symbols.get_symbol_by_name(name)[0]
            return dict(address=int(row['st_value']),size=int(row['st_size']))
        result={k:symbol('amr_lift_jog_'+k) for k in ('view','mailbox','trace')}
        if symbols.get_symbol_by_name('amr_lift_home_probe_view'):
            result['home_probe']=symbol('amr_lift_home_probe_view')
        if symbols.get_symbol_by_name('amr_lift_jog_hold_view'):
            result['hold_view']=symbol('amr_lift_jog_hold_view')
            result['hold_trace']=symbol('amr_lift_jog_hold_trace')
    assert result['mailbox']['size']==16 and result['view']['size']==4*len(VIEW)
    assert result['trace']['size'] in (400*24,512*24)
    for name in ('view','mailbox'):
        s=result[name];assert 0x20000000<=s['address']<s['address']+s['size']<=0x20020000
    s=result['trace'];assert 0x10000000<=s['address']<s['address']+s['size']<=0x10010000
    if 'home_probe' in result:
        s=result['home_probe'];assert s['size'] in (36,56) and 0x20000000<=s['address']<s['address']+s['size']<=0x20020000
    if 'hold_view' in result:
        s=result['hold_view'];assert s['size']==28 and 0x20000000<=s['address']<s['address']+s['size']<=0x20020000
        s=result['hold_trace'];assert s['size']==96*32 and 0x10000000<=s['address']<s['address']+s['size']<=0x10010000
    return result,planned

def decode_hold_ring(raw,head,count,capacity=96):
    assert capacity==96 and 0<=count<=capacity and 0<=head<capacity and len(raw)==capacity*32
    fields=['now_us','feedback_at','target_at','position','velocity','target','phase','flags']
    rows=[]
    for i in range(count):
        index=(head-count+i)%capacity
        rows.append(dict(zip(fields,struct.unpack_from('<IIIiiiII',raw,index*32))))
    return rows

def snapshot_hold(target,definitions):
    address=definitions['hold_view']['address'];fields=['version','enabled','head','count','total','capacity','frozen']
    for _ in range(20):
        first=target.read32(address)
        if first&1:continue
        view=dict(zip(fields,struct.unpack('<7I',bytes(target.read_memory_block8(address,28)))))
        if view['count']:
            if not view['frozen']:
                time.sleep(.01)
                continue
            raw=bytes(target.read_memory_block8(definitions['hold_trace']['address'],96*32))
            rows=decode_hold_ring(raw,view['head'],view['count'],view['capacity'])
        else:rows=[]
        if target.read32(address)==first==view['version']:return dict(view=view,samples=rows)
    raise RuntimeError('Holding diagnostic snapshot unstable')

def snapshot_home(target,definition):
    fields=['version','stage','first_edge_seen','exit_edge_seen','fine_edge_seen',
            'stage_position','first_edge','exit_edge','fine_edge']
    if definition['size']==56:fields+=['repeat_lower','cycle_count','fine_edge_1','fine_edge_2','fine_edge_3']
    for _ in range(20):
        first=target.read32(definition['address'])
        if first&1:continue
        raw=bytes(target.read_memory_block8(definition['address'],definition['size']))
        last=target.read32(definition['address'])
        values=dict(zip(fields,struct.unpack('<'+'I'*len(fields),raw)))
        if first==last==values['version'] and not last&1:
            for key in fields[5:9]+fields[11:]:
                if values[key]&0x80000000:values[key]-=0x100000000
            return values
    raise RuntimeError('Home probe snapshot unstable')

def snapshot(target,definition):
    address=definition['address']
    for _ in range(20):
        first=target.read32(address)
        if first&1:continue
        data=bytes(target.read_memory_block8(address,definition['size']))
        last=target.read32(address)
        values=dict(zip(VIEW,struct.unpack('<'+'I'*len(VIEW),data)))
        if first==last==values['version'] and not last&1:
            for key in SIGNED:
                if values[key]&0x80000000:values[key]-=0x100000000
            return values
    raise RuntimeError('Bench snapshot unstable')

def write_request(target,mailbox,sequence,cookie,operation,stamp):
    assert mailbox['size']==16 and 0x20000000<=mailbox['address']<=0x2001fff0
    assert 0<sequence<0x80000000 and cookie!=0 and operation in (1,2,3)
    address=mailbox['address']
    target.write32(address,0)
    target.write_memory_block8(address+4,list(struct.pack('<III',cookie,operation,stamp)))
    target.write32(address,sequence)  # Commit last. No writes outside 16 bytes.

def ros_guard(path,now):
    read_started=time.monotonic()
    # WSL atomic replacement can briefly deny Windows reads. Bound retries to
    # 50 ms; stale state and every motion guard still fail closed afterward.
    for attempt in range(11):
        try:
            packet=json.loads(path.read_text(encoding='utf-8'))
            break
        except (PermissionError,FileNotFoundError,json.JSONDecodeError):
            if attempt==10:raise
            time.sleep(.005)
    states=packet['states']
    now+=time.monotonic()-read_started
    assert 0<=now-packet['at']<2,'Observer stale/future'
    assert all(k in states and 0<=now-states[k]['at']<2 for k in ('drive','safety','mechanism','battery','system')),'ROS state missing/stale'
    d=states['drive']['data'];s=states['safety']['data'];m=states['mechanism']['data']
    b=states['battery']['data'];y=states['system']['data']
    assert s['data_valid'] and not s['di_bits']&0x80 and s['safety_latches']==0,'Safety not released/unlatched'
    assert d['velocity_valid'] and d['left_mm_s']==d['right_mm_s']==0,'Wheels not stationary'
    assert d['last_rx_seq']==d['last_exec_seq']==0,'Unexpected chassis command'
    assert m['lift_status_valid'] and m['rotate_status_valid'] and m['rotate_state']==1
    assert m['lift_fault_code']==m['rotate_fault_code']==0
    assert b['data_valid'] and b['bms_online'] and b['temperature_valid']
    assert y['agent_online'] and y['health_valid'] and y['watchdog_unhealthy_count']==0
    return {k:v['data'] for k,v in states.items()}

@contextmanager
def bench_session():
    from pyocd.core.helpers import ConnectHelper
    session=ConnectHelper.session_with_chosen_probe(unique_id='48FE52963630',
        target_override='stm32f407zetx',options={'connect_mode':'attach','resume_on_disconnect':False,'auto_unlock':False})
    if session is None:raise RuntimeError('SWD probe unavailable')
    with session:
        assert session.target.is_running(),'Core halted: this tool will not resume/reset'
        yield session

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--elf',type=Path,required=True);p.add_argument('--expected-hex',type=Path,required=True)
    p.add_argument('--out',type=Path,required=True);p.add_argument('--run',action='store_true')
    p.add_argument('--ros-latest',type=Path);p.add_argument('--ready-file',type=Path);p.add_argument('--start-file',type=Path)
    p.add_argument('--profile',choices=['down','return-upper','lower-home','lower-repeat'],default='down')
    p.add_argument('--layout-only',action='store_true');args=p.parse_args()
    return_upper=args.profile=='return-upper'
    lower_repeat=args.profile=='lower-repeat'
    lower_home=args.profile in ('lower-home','lower-repeat')
    description=('向上返回上限位：约0.5mm/s，最长5秒；触发即停车，再采集5秒保持。'
        if return_upper else '固定向下微动：约1mm/s，最长2秒，再采集5秒零速保持。')
    if lower_home:description='下限位回零实验：下行约1mm/s，触发后退出、细寻约0.5mm/s；全程最多120秒。'
    if lower_repeat:description='下限位重复细寻：退出/细寻约0.5mm/s，固定3次，每次保持5秒；全程最多60秒。'
    if args.run and (not args.ros_latest or not args.ready_file or not args.start_file or args.layout_only):
        p.error('--run requires fresh ROS feed and paired local gate files')
    if args.run and (args.ready_file.exists() or args.start_file.exists()):p.error('Old gate files forbidden')
    definition,planned=definitions(args.elf,args.expected_hex)
    if lower_home and 'home_probe' not in definition:p.error('Lower-home requires its matching diagnostic image')
    if lower_repeat and definition['home_probe']['size']!=56:p.error('Lower-repeat requires its extended edge view')
    result=dict(definitions=definition,profile=args.profile,started=False,events=[]);token=secrets.token_hex(16);sequence=0
    def gate_state(state,detail):
        if args.ready_file:
            publish_gate(args.ready_file,dict(state=state,token=token,detail=detail))
    if args.layout_only:
        args.out.write_text(json.dumps(result,indent=2)+'\n',encoding='utf-8');print(json.dumps(definition));return
    with bench_session() as session:
        target=session.target
        for start,end in planned.segments():
            assert 0x08000000<=start<end<=0x08080000
            assert bytes(target.read_memory_block8(start,end-start))==bytes(planned.tobinarray(start=start,end=end-1)),'Board HEX mismatch'
        result['firmware_matches']=True
        view=snapshot(target,definition['view']);result['initial']=view;cookie=view['cookie']
        def send(op):
            nonlocal sequence
            current=snapshot(target,definition['view']);assert current['cookie']==cookie
            sequence+=1;write_request(target,definition['mailbox'],sequence,cookie,op,current['now_us'])
            result['events'].append(dict(op=op,sequence=sequence,stamp=current['now_us']))
        try:
            if args.run:
                deadline=time.monotonic()+120
                while True:
                    view=snapshot(target,definition['view'])
                    assert target.is_running() and view['cookie']==cookie and view['phase']==0 and not view['attempted']
                    states=ros_guard(args.ros_latest,time.time())
                    assert view['flags']&1792==(1536 if lower_repeat else (512 if lower_home else (256 if return_upper else 0))),'Firmware profile mismatch'
                    required=0xbf if lower_repeat else (0x3f if return_upper else 0x7f)
                    assert view['ready'] and view['flags']&required==required,'Bench preflight blocked'
                    assert not return_upper or not view['flags']&0xc0,'Upper/lower limit already active'
                    assert not lower_repeat or not view['flags']&64,'Unexpected upper limit'
                    gate_state('ready',description)
                    if args.start_file.exists():
                        request=json.loads(args.start_file.read_text(encoding='utf-8'))
                        assert request==dict(token=token,action='start') and time.time()-args.start_file.stat().st_mtime<2
                        break
                    if time.monotonic()>=deadline:raise RuntimeError('Local start window timeout; no request sent')
                    time.sleep(.08)
                ros_guard(args.ros_latest,time.time());send(1);result['started']=True;gate_state('running','微动/停车/保持正在采集，异常按急停。')
                deadline=time.monotonic()+(65 if lower_repeat else (125 if lower_home else (14 if return_upper else 10)));ack=False;last_beat=0
                while time.monotonic()<deadline:
                    view=snapshot(target,definition['view']);result['last']=view
                    assert target.is_running() and view['cookie']==cookie
                    ros_guard(args.ros_latest,time.time())
                    if view['attempted']:ack=True
                    if view['phase']>=4:break
                    if ack and view['phase']==0:raise RuntimeError('Bench restarted: no automatic retry')
                    if (view['phase']==1 or (lower_home and view['phase'] in (2,3))) and time.monotonic()-last_beat>.08:
                        send(2);last_beat=time.monotonic()
                    time.sleep(.03)
                assert view['phase']==4 and view['reason']==0 and view['stopped'] and view['powered_hold_observed'],'Bench did not pass; see raw status'
                if lower_home:
                    home=snapshot_home(target,definition['home_probe'])
                    assert home['stage']==4 and all(home[k] for k in ('first_edge_seen','exit_edge_seen','fine_edge_seen'))
                    assert view['flags']&128 and not view['flags']&64,'Lower-limit completion missing'
                    if lower_repeat:assert home['repeat_lower']==1 and home['cycle_count']==3
                print('PASS: bounded '+args.profile+' jog, fresh stop proof and powered position-hold observation',flush=True)
                gate_state('done','采集完成，请确认托盘方向、停车及有无下滑。')
        except Exception as error:
            result['error']=str(error)
            if result['started']:
                try:send(3)
                except Exception as stop_error:result['stop_error']=str(stop_error)
            try:gate_state('failed',str(error))
            except Exception as gate_error:result['gate_error']=str(gate_error)
            raise
        finally:
            try:
                result['final']=snapshot(target,definition['view'])
                if 'home_probe' in definition:result['home_probe']=snapshot_home(target,definition['home_probe'])
                if 'hold_view' in definition:result['holding_diagnostic']=snapshot_hold(target,definition)
                count=result['final']['trace_count'];assert count<=definition['trace']['size']//24
                raw=bytes(target.read_memory_block8(definition['trace']['address'],count*24)) if count else b''
                result['trace']=[dict(zip(('now_us','position','velocity','target','phase','output_rc'),struct.unpack_from('<IiiiIi',raw,i*24))) for i in range(count)]
            finally:
                args.out.parent.mkdir(parents=True,exist_ok=True);args.out.write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n',encoding='utf-8')
    if not args.run:print(json.dumps(result['final']))
if __name__=='__main__':main()
