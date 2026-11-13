"""Single-writer acquisition policy; no ROS dependency and no motion API."""
import collections
import json
import os
import queue
import struct
import time
from pathlib import Path
try:
    from .storage import Store,QuotaError
    from .protocol import packets,snapshot,dictionary,describe
    from .host_probe import HostProbe
except ImportError:
    from storage import Store,QuotaError
    from protocol import packets,snapshot,dictionary,describe
    from host_probe import HostProbe

GAPS={'/mechanism_state':200000000,'/wheel/odom':200000000,
      '/system_status':600000000,'/safety_state':600000000,
      '/battery_state':600000000,'/firmware_diagnostics':3000000000,'/firmware_trace':1500000000}


class Engine:
    def __init__(self,root,**options):
        self.vehicle=options.pop('vehicle_id','unassigned')
        self.release_manifest=options.pop('release_manifest',{})
        self.probe=HostProbe(options.pop('host_proc','/host/proc'));self.previous_agents=None
        self.store=Store(root,**options)
        self.latest={'_received':{}};self.first_mono=None;self.gaps=set()
        self.seen=collections.OrderedDict();self.anchors={};self.boot=None
        self.last_snapshot=0;self.last_flush=0;self.last_cleanup=0
        self.last_mono=None;self.acks=collections.deque(maxlen=64)
        self.last_faults={};self.last_command={};self.silenced=set()
        prior=self.store.root/'status.json'
        try:old_status=json.loads(prior.read_text(encoding='utf-8')) if prior.exists() else {}
        except (ValueError,OSError):old_status={'write_errors':1,'last_error':'Previous status metadata unreadable'}
        self.previous_status=old_status;self.started=False
        self.errors=old_status.get('write_errors',0);self.bad_frames=old_status.get('bad_trace_frames',0)
        self.base_queue_drops=old_status.get('queue_drops',0);self.queue_drops=self.base_queue_drops
        self.ack_drops=old_status.get('ack_drops',0);self.capacity_drops=old_status.get('capacity_drops',0)
        self.base_errors=self.errors;self.base_bad_frames=self.bad_frames
        self.base_capacity_drops=self.capacity_drops;self.base_ack_drops=self.ack_drops
        self.gap_count=0
        self.last_error=old_status.get('last_error');self.received=collections.Counter();self.interface_valid=None
        identities=self.store.root/'firmware-identities.json'
        self.identities=json.loads(identities.read_text(encoding='utf-8')) if identities.exists() else {}
        for build,record in self.identities.items():
            if build in self.release_manifest and not record.get('manifest_available'):
                record['declared_release']=self.release_manifest[build];record['manifest_available']=True
                self._atomic('firmware-identities.json',self.identities)
        schema=self.store.root/'schema.json'
        if schema.exists() and json.loads(schema.read_text(encoding='utf-8'))!=json.loads(json.dumps(dictionary())):
            self.store.close()
            raise ValueError('History schema differs; preserve/export existing directory and use a new directory')
        self._atomic('schema.json',dictionary())

    def _start(self,mono,utc):
        if self.started:return
        self.started=True
        previous=self.previous_status
        self._append('recorder_start',{'previous_run':previous.get('run'),
            'previous_host_boot':previous.get('host_boot'),'previous_last_record_mono_ns':previous.get('last_record_mono_ns'),
            'previous_status_utc_ns':previous.get('utc_ns'),'current_host_boot':self.store.host_boot},mono,utc)

    def _atomic(self,name,value):
        path=self.store.root/name;tmp=path.with_suffix('.tmp')
        raw=json.dumps(value,ensure_ascii=False,indent=2,allow_nan=False).encode()
        if len(raw)>32768:raise ValueError('Metadata is too large')
        self.store._space(len(raw),True)
        with tmp.open('wb') as f:f.write(raw);f.flush();os.fsync(f.fileno())
        tmp.replace(path);self.store._sync_directory()

    def _append(self,kind,data,mono,utc,**kw):
        return self.store.append(kind,data,mono,utc,**kw)

    def event(self,code,details,mono,utc,incident=True):
        self._append('event',{'code':code,'details':details},mono,utc)
        if incident:self.store.trigger(code,mono,utc,details)

    def _edge(self,key,value,mono,utc,*,fault_when=True):
        previous=self.last_faults.get(key);self.last_faults[key]=value
        if previous is not None and previous!=value:
            self.event(key,{'previous':previous,'current':value},mono,utc,value==fault_when)

    def ingest(self,topic,data,mono,utc,publisher=None):
        self._start(mono,utc)
        self.received[topic]+=1
        if self.first_mono is None:self.first_mono=mono
        if topic=='/recorder/publishers':
            self._append('publisher_inventory',data,mono,utc);return
        if topic=='/firmware_trace':
            try:items=packets(data)
            except (ValueError,struct.error):self.bad_frames+=1;return
            self.latest['_received'][topic]=mono
            if topic in self.gaps:
                self.gaps.remove(topic);self.event('topic_restored',{'topic':topic},mono,utc,False)
            for packet in items:
                identity=(packet['boot'],packet['sequence'])
                if packet['kind_id']<=3:
                    self.anchors[packet['boot']]=min(self.anchors.get(packet['boot'],mono),mono-packet['uptime_us']*1000)
                while len(self.anchors)>16:self.anchors.pop(next(iter(self.anchors)))
                if packet['kind_id'] in (4,5,6,7):
                    # This is the ONLY source of firmware trace ACKs. Full fsync
                    # + directory durability + index commit precede this return.
                    ack=self.store.persist_evidence(packet['boot'],packet['sequence'],packet['raw'],mono,utc)
                    if len(self.acks)==self.acks.maxlen:self.ack_drops+=1
                    self.acks.append(ack)
                if identity in self.seen:continue
                self.seen[identity]=None
                if len(self.seen)>4096:self.seen.popitem(last=False)
                record={k:v for k,v in packet.items() if k!='raw'}
                record['publisher_gid']=publisher
                record['decoded']=describe(packet)
                record['source_mapping']='receive-based estimate; original source time retained'
                anchor=self.anchors.get(packet['boot'])
                estimate=anchor+packet['uptime_us']*1000 if anchor is not None else None
                if estimate is not None and estimate>mono:estimate=None
                record['estimated_occurrence_mono_ns']=estimate
                self._append('firmware_trace',record,mono,utc)
                if packet['kind_id']==1:
                    old=self.boot;self.boot=packet['boot']
                    self.event('mcu_boot',{'old':old,'new':self.boot},mono,utc,old is not None and old!=self.boot)
                    if record['decoded'].get('boot_identity_quality',0)==0:
                        self.event('boot_identity_unreliable',{'boot':self.boot},mono,utc)
                elif packet['kind_id'] in (4,5,6,7):
                    self.event('firmware_'+packet['kind'],record,mono,utc,False)
                    when=estimate if estimate is not None else mono
                    self.store.trigger('firmware_'+packet['kind'],when,utc-(mono-when),record)
            return
        previous=self.latest.get(topic)
        self.latest[topic]=data;self.latest['_received'][topic]=mono
        if topic in self.gaps:
            self.gaps.remove(topic);self.event('topic_restored',{'topic':topic},mono,utc,False)
        if topic in ('/cmd_vel','/mechanism_cmd'):
            values=(data['linear']['x'],data['angular']['z']) if topic=='/cmd_vel' else (data['lift_velocity'],data['rotate_velocity'])
            self._append('command',{'topic':topic,'publisher':publisher,'publisher_gid_available':publisher is not None,
                'values_le_f64':struct.pack('<2d',*values).hex()},mono,utc)
            if topic=='/cmd_vel':
                extra=[data['linear'][k] for k in ('y','z')]+[data['angular'][k] for k in ('x','y')]
                if any(v!=0 for v in extra):self.event('unused_twist_components',{'raw_le_f64':struct.pack('<4d',*extra).hex()},mono,utc,False)
            self.last_command[topic]=(mono,any(v!=0 for v in values));self.silenced.discard(topic)
        elif topic=='/firmware_diagnostics':
            self.interface_valid=data.get('interface_version')==401
            build=f"{int(data.get('build_id',0)):08x}"
            if build not in self.identities:
                declared=self.release_manifest.get(build)
                self.identities[build]={'build_id':build,'interface_version':data.get('interface_version'),
                    'first_seen_utc_ns':utc,'vehicle_id':self.vehicle,'declared_release':declared,
                    'manifest_available':declared is not None}
                if len(self.identities)>64:raise ValueError('Too many firmware versions; export/archive metadata explicitly')
                self._atomic('firmware-identities.json',self.identities)
            self._append('health',data,mono,utc)
            for field in ['build_id','startup_blocks','watchdog_unhealthy_count','ethernet_dma_errors','can_busoff_count','can_tx_failed']:
                if previous and previous.get(field)!=data.get(field):
                    self.event('diagnostic_change',{'field':field,'previous':previous.get(field),'current':data.get(field)},mono,utc,field in ['watchdog_unhealthy_count','can_busoff_count'])
            if not self.interface_valid:self._edge('unknown_interface',data.get('interface_version'),mono,utc,fault_when=data.get('interface_version'))
        elif topic=='/system_status':
            if previous:
                old=previous.get('uptime_ms',0);new=data.get('uptime_ms',0)
                if new<old and not (old>0xf0000000 and new<0x10000000):
                    self.event('mcu_restart_observed',{'previous_uptime':old,'current_uptime':new,'reset_cause':data.get('reset_cause_bits')},mono,utc)
            self._edge('agent_online',bool(data.get('agent_online')),mono,utc,fault_when=False)
        elif topic=='/mechanism_state':
            for field in ['rotate_velocity_valid','rotate_position_valid','rotate_zero_valid','lift_velocity_valid','lift_position_valid','lift_upper_valid','lift_lower_valid']:
                self._edge(field,bool(data.get(field)),mono,utc,fault_when=False)
            self._edge('mechanism_init_state',data.get('init_state'),mono,utc,fault_when=5)
        elif topic=='/safety_state':
            if previous!=data:self._append('safety',data,mono,utc)
            for field in ['estop_pressed','bumper_front_active','bumper_rear_active','bms_offline_latched']:
                self._edge(field,bool(data.get(field)),mono,utc)
        elif topic=='/battery_state':
            self._edge('bms_online',bool(data.get('bms_online')),mono,utc,fault_when=False)
            self._edge('charging',bool(data.get('charging')),mono,utc,fault_when=None)
            # Battery fields are in compact10Hz state; retain complete1Hz values.
            if previous is None or data.get('uptime_ms',0)//1000!=previous.get('uptime_ms',0)//1000:
                self._append('battery',data,mono,utc)

    def tick(self,mono,utc,clock_trusted=False):
        self._start(mono,utc)
        if self.first_mono is None:self.first_mono=mono
        for topic,limit in GAPS.items():
            stamp=self.latest['_received'].get(topic,self.first_mono)
            if mono-stamp>=limit and topic not in self.gaps:
                self.gap_count+=1
                self.gaps.add(topic);self.event('topic_gap_observed',{'topic':topic,'age_ns':mono-stamp,'not_proof_of_session_exit':True},mono,utc)
        for topic,(stamp,nonzero) in self.last_command.items():
            timeout=800000000 if topic=='/cmd_vel' else 500000000
            if nonzero and mono-stamp>=timeout and topic not in self.silenced:
                self.silenced.add(topic);self.event('command_silence_observed',{'topic':topic,'age_ns':mono-stamp},mono,utc)
        if mono-self.last_snapshot>=20000000:
            # Separate scheduling state: high rate50Hz ring, low rate10Hz disk.
            low_rate=mono-getattr(self,'last_low_rate',0)>=100000000
            if low_rate:self.last_low_rate=mono
            self.last_snapshot=mono
            self._append('snapshot',{'schema':1,'bytes':snapshot(self.latest,mono).hex(),
                'interface_valid':self.interface_valid},mono,utc,high_rate=not low_rate,clock_trusted=clock_trusted)
        if mono-self.last_flush>=10**9:
            host=self.probe.collect(mono,self.store.root)
            self._append('host_health',host,mono,utc)
            if host.get('agent_scan_complete') and not host.get('probe_error'):
                agents=host['agents']
                if self.previous_agents is not None and agents!=self.previous_agents:
                    self.event('agent_process_identity_changed',{'previous':self.previous_agents,'current':agents},mono,utc)
                self.previous_agents=agents
            self.store.flush();self.last_flush=mono;self.status(mono,utc)
        if mono-self.last_cleanup>=60*10**9:
            self.store.cleanup(utc,mono);self.last_cleanup=mono

    def pressure(self,exc):
        self.errors+=1;self.last_error=str(exc)
        self.capacity_drops+=len(self.store.pending)+len(self.store.incidents)
        self.store.pending=[];self.store.pending_bytes=0;self.store.incidents=[]
        # Leave existing partial incident marked incomplete; bounded memory.
        self.store.active=None
        if self.store.stream:
            self.store.stream.close();self.store.stream=None;self.store.stream_path=None

    def status(self,mono,utc):
        coverage=self.store.proven_coverage(mono)
        recorded_span=self.store.db.execute("SELECT COALESCE(SUM(span_ns),0) FROM segments WHERE kind='continuous' AND corrupt=0").fetchone()[0]
        state={'schema':1,'run':self.store.run,'host_boot':self.store.host_boot,
               'vehicle_id':self.vehicle,'vehicle_identity_assigned':self.vehicle!='unassigned',
               'utc_ns':utc,'mono_ns':mono,'usage_bytes':self.store.usage(),'quota_bytes':self.store.quota,
               'last_record_mono_ns':self.store.last_mono,
               'queue_drops':self.queue_drops,'capacity_drops':self.capacity_drops,'write_errors':self.errors,
               'queue_drops_this_run':self.queue_drops-self.base_queue_drops,
               'capacity_drops_this_run':self.capacity_drops-self.base_capacity_drops,
               'write_errors_this_run':self.errors-self.base_errors,
               'bad_trace_frames_this_run':self.bad_frames-self.base_bad_frames,
               'ack_drops_this_run':self.ack_drops-self.base_ack_drops,
               'last_error':self.last_error,'bad_trace_frames':self.bad_frames,'ack_drops':self.ack_drops,
               'firmware_trace_seen':self.received['/firmware_trace']>0,
               'ring_overwritten':self.store.ring_dropped,'topic_gaps':sorted(self.gaps),
               'gap_events_this_run':self.gap_count,
               'received':dict(self.received),'clock_trusted':self.store.clock_trusted,
               'clock_jump_invalidated_this_run':self.store.clock_invalidated,
               'storage_complete':not(self.queue_drops or self.capacity_drops or self.errors or self.store.corrupt),
               'source_complete':not self.gaps and self.interface_valid is True and self.received['/firmware_trace']>0,
               'proven_coverage_ns':coverage,'recorded_closed_segment_span_ns':recorded_span,'retention_target_ns':self.store.retention,
               'retention_complete':coverage>=self.store.retention and recorded_span>=self.store.retention and not(self.queue_drops or self.capacity_drops or self.errors or self.store.corrupt),
               'current_capture_complete':not(self.queue_drops-self.base_queue_drops or self.capacity_drops-self.base_capacity_drops
                   or self.errors-self.base_errors or self.store.corrupt or self.bad_frames-self.base_bad_frames or self.gaps)
                   and self.interface_valid is True and self.received['/firmware_trace']>0}
        self._atomic('status.json',state)
        return state

    def close(self):self.store.close()
