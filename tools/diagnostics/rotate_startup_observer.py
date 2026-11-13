"""Subscriptions only; observe one empty-load automatic center HOME and hold.
The separate local controller starts/stops the Agent. This tool sends no goals,
Cancel, motor commands, configuration writes or reset requests.
"""

# Resolve both the grouped repository layout and flat exported tool bundles.
from pathlib import Path as _AMR_ToolPath
import sys as _AMR_tool_sys
_AMR_TOOLS_DIR = _AMR_ToolPath(__file__).resolve().parent
if (_AMR_TOOLS_DIR.parent / '_tool_entry.py').is_file():
    _AMR_TOOLS_DIR = _AMR_TOOLS_DIR.parent
if str(_AMR_TOOLS_DIR) not in _AMR_tool_sys.path:
    _AMR_tool_sys.path.insert(0, str(_AMR_TOOLS_DIR))

import argparse,json,os,time
from pathlib import Path
import rclpy
from rclpy.qos import qos_profile_sensor_data
from rosidl_runtime_py.convert import message_to_ordereddict as convert
from amr_msgs.msg import SystemStatus,SafetyState,MechanismState,BatteryState
from rotate_startup_guard import check_states,check_held_states,describe_streams,validate_observer_activation

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--out',required=True);p.add_argument('--status-file',required=True)
    p.add_argument('--verify-held',action='store_true',help='Subscriptions only: verify streams at held ESTOP; never reports HOME passed')
    p.add_argument('--connect-file',help='Defer ROS context/subscriptions until Agent is started by controller')
    p.add_argument('--connect-token',help='Nonce for this observer activation only; never a motor command')
    args=p.parse_args();out=Path(args.out);status=Path(args.status_file)
    assert not out.exists() and not status.exists(),'Fresh trial paths required'
    if bool(args.connect_file)!=bool(args.connect_token):p.error('connect-file and connect-token are required together')
    connect=Path(args.connect_file) if args.connect_file else None
    if connect is not None:assert not connect.exists(),'Fresh observer activation path required'
    node=None
    latest={};counts={};subs=[];samples=[];error=None;passed=False;publishers={};endpoints={}
    mode='held_stream_check' if args.verify_held else 'home'
    env={key:os.environ.get(key) for key in ('ROS_DOMAIN_ID','ROS_LOCALHOST_ONLY','RMW_IMPLEMENTATION','ROS_DISCOVERY_SERVER','FASTRTPS_DEFAULT_PROFILES_FILE')}
    def snapshot():
        return dict(passed=passed,mode=mode,error=error,samples=samples,dds_initialized=node is not None,
            diagnostics=describe_streams(latest,counts,time.monotonic()),publishers=publishers,
            last_states={key:value[1] for key,value in latest.items()},environment=env,
            process_id=os.getpid(),endpoints=endpoints)
    def save_output():
        tmp=out.with_suffix('.tmp');tmp.write_text(json.dumps(snapshot(),ensure_ascii=False,indent=2)+'\n',encoding='utf-8')
        for attempt in range(10):
            try:tmp.replace(out);return
            except PermissionError:
                if attempt==9:raise
                time.sleep(.005)
    def save_status(state):
        tmp=status.with_suffix('.tmp')
        tmp.write_text(json.dumps(dict(state=state,mode=mode,wall_time=time.time(),error=error,dds_initialized=node is not None,
            diagnostics=describe_streams(latest,counts,time.monotonic()),publishers=publishers)),encoding='utf-8')
        for attempt in range(10):
            try:tmp.replace(status);return
            except PermissionError:
                if attempt==9:raise
                time.sleep(.005)
    try:
        if connect is not None:
            deadline=time.monotonic()+630
            while time.monotonic()<deadline:
                save_status('prepared')
                if connect.exists():
                    validate_observer_activation(json.loads(connect.read_text(encoding='utf-8')),
                        args.connect_token,time.time()-connect.stat().st_mtime)
                    break
                time.sleep(.1)
            else:raise RuntimeError('Observer activation timed out; no ROS context created')
        rclpy.init();node=rclpy.create_node('rotate_startup_home_observer')
        for name,kind,topic in [('drive',SystemStatus,'system_status'),('safety',SafetyState,'safety_state'),
            ('mechanism',MechanismState,'mechanism_state'),('battery',BatteryState,'battery_state'),('system',SystemStatus,'system_status')]:
            def receive(msg,name=name):
                latest[name]=(time.monotonic(),convert(msg));counts[name]=counts.get(name,0)+1
            subs.append(node.create_subscription(kind,topic,receive,qos_profile_sensor_data))
        # Waiting for the button/Agent is not permission to move. No publications.
        save_status('listening');began=None;stable=None;angles=[];last_save=last_graph=0
        deadline=time.monotonic()+780
        while time.monotonic()<deadline:
            rclpy.spin_once(node,timeout_sec=.02);now=time.monotonic()
            if now-last_graph>=1:
                publishers={topic:node.count_publishers(topic) for topic in ('system_status','safety_state','mechanism_state','battery_state')}
                # Discovery alone does not prove samples arrived. Preserve both
                # endpoint identities and QoS to diagnose zero-callback cases.
                endpoints={}
                for topic in publishers:
                    endpoints[topic]={}
                    for side,method in (('publishers',node.get_publishers_info_by_topic),
                                        ('subscriptions',node.get_subscriptions_info_by_topic)):
                        endpoints[topic][side]=[dict(node=info.node_name,
                            gid=bytes(info.endpoint_gid).hex(),type=info.topic_type,
                            reliability=str(info.qos_profile.reliability),
                            durability=str(info.qos_profile.durability)) for info in method(topic)]
                save_output();last_graph=now
            if len(latest)<5:
                if now-last_save>.2:save_status('listening');last_save=now
                continue
            if began is None:began=now
            complete=check_held_states(latest,now) if args.verify_held else check_states(latest,now)
            assert now-began<125,'Automatic HOME/hold observation timed out'
            if complete:
                if stable is None:stable=now;angles=[]
                if not args.verify_held:
                    angles.append(latest['mechanism'][1]['rotate_position_mrad'])
                    assert max(angles)-min(angles)<=3,'Position drift during holding'
                if now-stable>=5:passed=True;break
            else:stable=None;angles=[]
            if now-last_save>=.1:
                samples.append(dict(at=now,states={k:v[1] for k,v in latest.items()}))
                save_status('holding' if complete else 'observing');last_save=now
        assert passed,'Observer deadline exceeded'
        print('PASS: '+('held-ESTOP streams received for 5s; no HOME qualification' if args.verify_held else
            'automatic HOME reported valid and stationary for 5s; inspect SWD edges and physical tray'),flush=True)
    except BaseException as exc:
        error=type(exc).__name__+': '+str(exc);print('FAILED: '+error,flush=True)
    finally:
        save_output()
        save_status('done' if passed else 'failed')
        if node is not None:node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
    if not passed:raise SystemExit(1)
if __name__=='__main__':main()
