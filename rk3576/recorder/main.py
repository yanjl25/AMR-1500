#!/usr/bin/env python3
"""AMR recorder CLI. run subscribes to motion topics; only trace ACK is published."""
import argparse
import json
import os
from pathlib import Path
import queue
import signal
import sqlite3
import sys
import threading
import time
import zlib
try:
    from .engine import Engine
    from .storage import Store,QuotaError,read_chunks,file_sha256
    from .protocol import decode_snapshot,describe,packets
except ImportError:
    from engine import Engine
    from storage import Store,QuotaError,read_chunks,file_sha256
    from protocol import decode_snapshot,describe,packets


def run(args):
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import QoSProfile,ReliabilityPolicy,DurabilityPolicy
    from rosidl_runtime_py.convert import message_to_ordereddict
    from amr_msgs.msg import SystemStatus,FirmwareDiagnostics,BatteryState,MechanismState,SafetyState,MechanismCommand
    from nav_msgs.msg import Odometry
    from geometry_msgs.msg import Twist
    from std_msgs.msg import ByteMultiArray,UInt64MultiArray
    inbox=queue.Queue(maxsize=2048);stop=threading.Event();ready=threading.Event()
    shared={'engine':None,'fatal':None,'dropped':0}

    def writer():
        engine=None
        try:
            manifest=json.loads(args.release_manifest.read_text(encoding='utf-8')) if args.release_manifest else {}
            engine=Engine(args.root,quota=args.quota,reserve=min(512*1024**2,args.quota//2),
                vehicle_id=args.vehicle_id,release_manifest=manifest,host_proc=args.host_proc)
            shared['engine']=engine;ready.set()
            while not stop.is_set() or not inbox.empty():
                try:item=inbox.get(timeout=.2)
                except queue.Empty:continue
                kind,topic,data,mono,utc,gid=item
                try:
                    engine.queue_drops=engine.base_queue_drops+shared['dropped']
                    if kind=='tick':engine.tick(mono,utc,args.trust_clock)
                    else:engine.ingest(topic,data,mono,utc,gid)
                except (QuotaError,OSError) as exc:
                    engine.pressure(exc)
                    try:engine.status(mono,utc)
                    except (QuotaError,OSError):pass
                except (ValueError,KeyError,TypeError,OverflowError) as exc:
                    engine.errors+=1;engine.last_error=type(exc).__name__+': '+str(exc)
                finally:inbox.task_done()
        except BaseException as exc:shared['fatal']=repr(exc);ready.set();stop.set()
        finally:
            if engine:
                try:engine.status(time.monotonic_ns(),time.time_ns());engine.close()
                except (QuotaError,OSError):pass

    thread=threading.Thread(target=writer,name='history-writer',daemon=True);thread.start()
    if not ready.wait(30) or shared['fatal']:raise RuntimeError(shared['fatal'] or 'Writer initialization timeout')
    rclpy.init();node=rclpy.create_node('amr_history_recorder')
    qos=QoSProfile(depth=16,reliability=ReliabilityPolicy.BEST_EFFORT,durability=DurabilityPolicy.VOLATILE)
    ack_pub=node.create_publisher(UInt64MultiArray,'/firmware_trace_ack',qos)

    def enqueue(kind,topic,data,gid=None):
        item=(kind,topic,data,time.monotonic_ns(),time.time_ns(),gid)
        try:inbox.put_nowait(item)
        except queue.Full:shared['dropped']+=1

    def callback(msg,info,topic):
        # Humble ByteMultiArray is a sequence of one-byte bytes, not uint8[].
        if topic=='/firmware_trace':
            data=b''.join(bytes((x,)) if isinstance(x,int) else x for x in msg.data) if len(msg.data)<=512 else b''
        elif topic=='/wheel/odom':
            # Covariance/header are outside the recorded field contract. Avoid
            # recursive conversion of72 covariance floats on every50Hz sample.
            pose=msg.pose.pose;twist=msg.twist.twist
            data={'pose':{'pose':{'position':{'x':pose.position.x,'y':pose.position.y},
                'orientation':{'z':pose.orientation.z,'w':pose.orientation.w}}},
                'twist':{'twist':{'linear':{'x':twist.linear.x},'angular':{'z':twist.angular.z}}}}
        elif topic=='/cmd_vel':
            data={'linear':{k:getattr(msg.linear,k) for k in ('x','y','z')},
                  'angular':{k:getattr(msg.angular,k) for k in ('x','y','z')}}
        else:
            # SDK401 custom messages contain scalars and fixed primitive arrays.
            # Avoid rosidl's recursive type inspection on every primitive field.
            data={}
            for key in msg.get_fields_and_field_types():
                value=getattr(msg,key)
                if hasattr(value,'tolist'):value=value.tolist()
                elif isinstance(value,(tuple,list)):value=list(value)
                elif not isinstance(value,(bool,int,float,str)):value=message_to_ordereddict(value)
                data[key]=value
        gid=bytes(info.publisher_gid).hex() if info is not None else None
        enqueue('message',topic,data,gid)

    subscriptions=[]
    for topic,kind in [('/system_status',SystemStatus),('/firmware_diagnostics',FirmwareDiagnostics),
        ('/battery_state',BatteryState),('/mechanism_state',MechanismState),('/safety_state',SafetyState),
        ('/wheel/odom',Odometry),('/cmd_vel',Twist),('/mechanism_cmd',MechanismCommand),('/firmware_trace',ByteMultiArray)]:
        # Older Humble passes only the message; later rclpy may supply info.
        # Never synthesize a per-message GID from endpoint discovery.
        def make_receiver(name):
            def receive(msg,info=None):callback(msg,info,name)
            return receive
        subscriptions.append(node.create_subscription(kind,topic,make_receiver(topic),qos))

    last_inventory=0
    def timer():
        nonlocal last_inventory
        enqueue('tick',None,None)
        if time.monotonic_ns()-last_inventory>=10**9:
            last_inventory=time.monotonic_ns();inventory={}
            for topic in ('/cmd_vel','/mechanism_cmd'):
                inventory[topic]=[{'node':item.node_namespace.rstrip('/')+'/'+item.node_name,
                    'endpoint_gid':bytes(item.endpoint_gid).hex()} for item in node.get_publishers_info_by_topic(topic)]
            enqueue('message','/recorder/publishers',inventory)
        engine=shared['engine']
        if engine.acks:
            boot,seq=engine.acks.popleft();ack=UInt64MultiArray();ack.data=[int(boot,16),seq];ack_pub.publish(ack)
        if shared['fatal']:stop.set()

    node.create_timer(.02,timer)
    signal.signal(signal.SIGTERM,lambda *_:stop.set())
    signal.signal(signal.SIGINT,lambda *_:stop.set())
    executor=SingleThreadedExecutor();executor.add_node(node)
    try:
        while not stop.is_set():executor.spin_once(timeout_sec=.1)
    finally:
        executor.shutdown();node.destroy_node();rclpy.shutdown();stop.set();thread.join(timeout=15)
    if shared['fatal'] or thread.is_alive():raise RuntimeError(shared['fatal'] or 'Writer shutdown timeout')


def query_index(root):
    """Read-only querying also works for single-incident exports without SQLite."""
    db=None
    try:
        db=sqlite3.connect((root/'index.sqlite').resolve().as_uri()+'?mode=ro',uri=True)
        db.execute('SELECT path,start_ns,end_ns,kind FROM segments LIMIT 1').fetchall()
        db.execute('SELECT id,start_ns,end_ns,path,complete FROM incidents LIMIT 1').fetchall()
        return db
    except sqlite3.Error:
        if db:db.close()
    db=sqlite3.connect(':memory:')
    db.executescript('CREATE TABLE segments(path,start_ns,end_ns,kind); CREATE TABLE incidents(id PRIMARY KEY,start_ns,end_ns,path,complete);')
    for path in root.glob('*.amrl*'):
        start=end=None
        try:
            for rows in read_chunks(path):
                for row in rows:
                    stamp=row['utc_ns'];start=stamp if start is None else min(start,stamp)
                    end=stamp if end is None else max(end,stamp)
                    if row['kind']=='incident_metadata':
                        a=row['data'];db.execute('INSERT OR REPLACE INTO incidents VALUES(?,?,?,?,?)',
                            (a['id'],a['start_ns'],a['end_ns'],path.name,int(a.get('post_complete',False))))
        except (ValueError,OSError,zlib.error) as exc:print(f'{path.name}: {exc}',file=sys.stderr)
        db.execute('INSERT INTO segments VALUES(?,?,?,?)',(path.name,start,end,'continuous'))
    return db


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root',type=Path,default=Path('/records/history'))
    sub=parser.add_subparsers(dest='command',required=True)
    record=sub.add_parser('run');record.add_argument('--quota',type=int,default=5*1024**3-2*1024**2)
    record.add_argument('--trust-clock',action='store_true',help='Only after host UTC synchronization is verified')
    record.add_argument('--vehicle-id',default=os.environ.get('AMR_VEHICLE_ID','unassigned'))
    record.add_argument('--release-manifest',type=Path,help='Public build-ID keyed source/config/SDK identity JSON, no credentials')
    record.add_argument('--host-proc',default='/host/proc')
    sub.add_parser('status')
    export=sub.add_parser('export');export.add_argument('destination',type=Path)
    export.add_argument('--incident',help='Export one incident and its raw firmware evidence')
    query=sub.add_parser('query');query.add_argument('--kind');query.add_argument('--limit',type=int,default=100)
    query.add_argument('--incident')
    query.add_argument('--from-ns',type=int,default=0);query.add_argument('--to-ns',type=int,default=2**63-1)
    sub.add_parser('verify')
    sub.add_parser('incidents')
    args=parser.parse_args()
    if args.command=='run':
        if not 1024**2<=args.quota<=5*1024**3-2*1024**2:parser.error('Quota must be1MiB..5GiB minus2MiB Docker log allowance')
        run(args);return
    if args.command=='status':
        print((args.root/'status.json').read_text(encoding='utf-8'));return
    if args.command=='verify':
        bad=[];records=0
        for path in args.root.glob('*.amrl*'):
            try:
                for rows in read_chunks(path):records+=len(rows)
            except (ValueError,OSError,zlib.error) as exc:bad.append({'file':path.name,'error':str(exc)})
        checked=0;manifest=args.root/'export-sha256.json'
        if manifest.exists():
            try:
                if manifest.stat().st_size>1024*1024:raise ValueError('Oversized export manifest')
                entries=json.loads(manifest.read_text(encoding='utf-8'))
                if not isinstance(entries,dict):raise ValueError('Invalid export manifest')
                for name,digest in entries.items():
                    path=args.root/name
                    if Path(name).is_absolute() or '..' in Path(name).parts or path.is_symlink() or not path.resolve().is_relative_to(args.root.resolve()):raise ValueError('Unsafe export path')
                    if file_sha256(path)!=digest:raise ValueError('SHA256 mismatch: '+name)
                    checked+=1
            except (ValueError,OSError) as exc:bad.append({'file':manifest.name,'error':str(exc)})
        print(json.dumps({'records':records,'bad':bad,'export_manifest_present':manifest.exists(),'export_files_verified':checked}));raise SystemExit(bool(bad))
    if args.command in ('query','incidents'):
        db=query_index(args.root)
        if args.command=='incidents':
            try:
                for row in db.execute('SELECT id,start_ns,end_ns,complete FROM incidents ORDER BY start_ns'):
                    print(json.dumps(dict(zip(['id','start_ns','end_ns','post_window_complete'],row))))
            finally:db.close()
            return
        if args.incident:
            record=db.execute('SELECT path FROM incidents WHERE id=?',(args.incident,)).fetchone()
            if not record:raise ValueError('Unknown incident ID')
            paths=[args.root/record[0]]
        else:
            paths=[args.root/r[0] for r in db.execute("SELECT path FROM segments WHERE kind IN ('continuous','evidence') AND start_ns<=? AND end_ns>=? ORDER BY start_ns,path",(args.to_ns,args.from_ns))]
            # Active files are intentionally absent from the closed-file index.
            paths.extend(p for p in args.root.glob('continuous-*.partial') if p not in paths)
        db.close()
        count=0
        for path in paths:
            try:
                for rows in read_chunks(path):
                    for row in rows:
                        if args.kind and row['kind']!=args.kind:continue
                        if not args.from_ns<=row['utc_ns']<=args.to_ns:continue
                        if row['kind']=='snapshot':row['decoded']=decode_snapshot(bytes.fromhex(row['data']['bytes']))
                        if row['kind']=='firmware_evidence':row['decoded']=describe(packets(bytes.fromhex(row['data']['packet_hex']))[0])
                        row['file']=path.name
                        print(json.dumps(row,ensure_ascii=False));count+=1
                        if count>=args.limit:return
            except (ValueError,OSError,zlib.error) as exc:print(f'{path.name}: {exc}',file=sys.stderr)
        return
    store=Store(args.root)
    try:print(json.dumps({'exported_files':len(store.export(args.destination,args.incident))}))
    finally:store.close()


if __name__=='__main__':main()
