"""CRC-framed compressed append log, rebuildable index, bounded incident rings.

Times are supplied by the caller (monotonic ns and UTC ns). Only the writer owns
this object. Control/subscription callbacks must use a bounded queue instead.
"""
import collections
import hashlib
import json
import os
from pathlib import Path
import sqlite3
import struct
import tarfile
import uuid
import zlib

MAGIC=b'AMRL1\x00\x00\x00'
FRAME=struct.Struct('<III')  # compressed length, raw length, CRC32(raw)
MAX_RAW=1024*1024
DAY=86400*10**9


class QuotaError(RuntimeError):
    pass


def file_sha256(path):
    digest=hashlib.sha256()
    with Path(path).open('rb') as source:
        for chunk in iter(lambda:source.read(1024*1024),b''):digest.update(chunk)
    return digest.hexdigest()


def encode(records):
    raw=json.dumps(records,ensure_ascii=False,separators=(',',':'),allow_nan=False).encode()
    if len(raw)>MAX_RAW:
        raise ValueError('Chunk exceeds bounded raw size')
    compressed=zlib.compress(raw,3)
    return FRAME.pack(len(compressed),len(raw),zlib.crc32(raw))+compressed


def read_chunks(path):
    """Yield verified chunks. A torn/corrupt tail raises; preceding chunks survive."""
    with Path(path).open('rb') as stream:
        if stream.read(len(MAGIC))!=MAGIC:
            raise ValueError('Unknown log format')
        while True:
            header=stream.read(FRAME.size)
            if not header:return
            if len(header)!=FRAME.size:raise ValueError('Truncated frame header')
            size,raw_size,crc=FRAME.unpack(header)
            if size>MAX_RAW+4096 or raw_size>MAX_RAW:raise ValueError('Frame size out of range')
            packed=stream.read(size)
            if len(packed)!=size:raise ValueError('Truncated frame body')
            decoder=zlib.decompressobj()
            raw=decoder.decompress(packed,raw_size+1)
            if len(raw)!=raw_size or not decoder.eof or decoder.unused_data or zlib.crc32(raw)!=crc:
                raise ValueError('Frame CRC/length mismatch')
            rows=json.loads(raw)
            if not isinstance(rows,list):raise ValueError('Chunk is not a record list')
            yield rows


class Store:
    def __init__(self,root,*,quota=5*1024**3,reserve=512*1024**2,
                 retention_ns=7*DAY,pre_ns=60*10**9,post_ns=30*10**9,
                 ring_bytes=16*1024**2,segment_bytes=8*1024**2,
                 segment_ns=600*10**9):
        if not 0<reserve<quota:raise ValueError('Invalid reserve/quota')
        self.root=Path(root);self.root.mkdir(parents=True,exist_ok=True)
        self.guard=(self.root/'writer.lock').open('a+b')
        if self.guard.tell()==0:self.guard.write(b'0');self.guard.flush()
        self.guard.seek(0)
        try:
            if os.name=='nt':
                import msvcrt
                msvcrt.locking(self.guard.fileno(),msvcrt.LK_NBLCK,1)
            else:
                import fcntl
                fcntl.flock(self.guard.fileno(),fcntl.LOCK_EX|fcntl.LOCK_NB)
        except OSError:
            self.guard.close();raise RuntimeError('Recorder/export already owns history')
        self.closed=False
        boot_file=Path('/proc/sys/kernel/random/boot_id')
        self.host_boot=boot_file.read_text().strip() if boot_file.exists() else 'unknown-'+uuid.uuid4().hex
        self.quota=quota;self.reserve=reserve;self.retention=retention_ns
        self.pre=pre_ns;self.post=post_ns;self.ring_limit=ring_bytes
        self.segment_bytes=segment_bytes;self.segment_ns=segment_ns
        if not 0<reserve<quota:raise ValueError('Invalid reserve/quota')
        self.run=uuid.uuid4().hex;self.ring=collections.deque();self.ring_used=0
        self.pending=[];self.pending_bytes=0;self.active=None;self.active_start=0
        self.last_wall=None;self.last_mono=None;self.clock_trusted=False
        self.clock_invalidated=False
        self.dropped=0;self.ring_dropped=0;self.corrupt=[];self.incidents=[]
        self.stream=None;self.stream_path=None;self.segment_id=None
        try:self._initialize_index()
        except BaseException:
            if hasattr(self,'db'):self.db.close()
            self.guard.close();self.closed=True
            raise

    def _initialize_index(self):
        self.db=sqlite3.connect(self.root/'index.sqlite')
        try:self.db.execute('PRAGMA quick_check').fetchone()
        except sqlite3.DatabaseError:
            self.db.close();(self.root/'index.sqlite').rename(self.root/('index-corrupt-'+uuid.uuid4().hex+'.sqlite'))
            self.db=sqlite3.connect(self.root/'index.sqlite')
        self.db.execute('PRAGMA journal_mode=DELETE')
        self.db.execute('PRAGMA synchronous=FULL')
        self.db.executescript('''CREATE TABLE IF NOT EXISTS segments(
            path TEXT PRIMARY KEY,start_ns INTEGER,end_ns INTEGER,kind TEXT,bytes INTEGER,corrupt INTEGER);
            CREATE TABLE IF NOT EXISTS incidents(
            id TEXT PRIMARY KEY,start_ns INTEGER,end_ns INTEGER,path TEXT,triggers TEXT,complete INTEGER);
            CREATE TABLE IF NOT EXISTS evidence(
            boot TEXT,seq INTEGER,path TEXT,PRIMARY KEY(boot,seq));
            CREATE TABLE IF NOT EXISTS retained_age(
            path TEXT PRIMARY KEY,age_ns INTEGER,anchor_mono INTEGER,host_boot TEXT);''')
        columns={r[1] for r in self.db.execute('PRAGMA table_info(segments)')}
        if 'end_mono' not in columns:self.db.execute('ALTER TABLE segments ADD COLUMN end_mono INTEGER')
        if 'host_boot' not in columns:self.db.execute('ALTER TABLE segments ADD COLUMN host_boot TEXT')
        if 'span_ns' not in columns:self.db.execute('ALTER TABLE segments ADD COLUMN span_ns INTEGER')
        self.recover()

    def _sync_directory(self):
        if os.name!='nt':
            fd=os.open(self.root,os.O_RDONLY|os.O_DIRECTORY)
            try:os.fsync(fd)
            finally:os.close(fd)

    def usage(self):
        return sum(p.stat().st_size for p in self.root.rglob('*') if p.is_file())

    def _space(self,size,emergency=False):
        limit=self.quota if emergency else self.quota-self.reserve
        # Leave space for SQLite transactions, small gaps, rotation and health.
        if self.usage()+size+262144>limit:raise QuotaError('History quota exhausted; young data retained')

    def _index(self,path,kind='continuous'):
        start=end=mono=host=first_mono=None;bad=False
        try:
            for rows in read_chunks(path):
                for row in rows:
                    wall=row['utc_ns'];start=wall if start is None else min(start,wall)
                    end=wall if end is None else max(end,wall)
                    mono=row.get('mono_ns');host=row.get('host_boot')
                    if first_mono is None:first_mono=mono
                    if row.get('kind')=='incident_metadata':
                        a=row['data']
                        self.db.execute('INSERT OR REPLACE INTO incidents VALUES(?,?,?,?,?,?)',
                            (a['id'],a['start_ns'],a['end_ns'],path.name,json.dumps(a),int(a.get('post_complete',False))))
                    if row.get('kind')=='firmware_evidence':
                        a=row['data'];self.db.execute('INSERT OR REPLACE INTO evidence VALUES(?,?,?)',(a['boot'],a['seq'],path.name))
        except (ValueError,zlib.error,UnicodeError,json.JSONDecodeError,KeyError):
            bad=True;self.corrupt.append(str(path.name))
        span=max(0,mono-first_mono) if mono is not None and first_mono is not None else 0
        self.db.execute('INSERT OR REPLACE INTO segments VALUES(?,?,?,?,?,?,?,?,?)',
            (path.name,start,end,kind,path.stat().st_size,int(bad),mono,host,span))
        if mono is not None:self.db.execute('INSERT OR IGNORE INTO retained_age VALUES(?,?,?,?)',(path.name,0,mono,host))

    def recover(self):
        """Never delete damaged evidence. Index valid prefix, mark the missing tail."""
        for path in self.root.glob('*.amrl*'):
            self._index(path,'incident' if path.name.startswith('incident-') else 'evidence' if path.name.startswith('evidence-') else 'continuous')
        for row in list(self.db.execute('SELECT path FROM segments')):
            if not (self.root/row[0]).exists():self.db.execute('DELETE FROM segments WHERE path=?',row)
        self.db.commit()

    def _record(self,kind,data,mono,utc):
        return {'schema':1,'run':self.run,'host_boot':self.host_boot,'mono_ns':mono,'utc_ns':utc,'kind':kind,'data':data}

    def append(self,kind,data,mono,utc,*,high_rate=False,clock_trusted=False):
        row=self._record(kind,data,mono,utc)
        size=len(json.dumps(row,separators=(',',':'),allow_nan=False).encode())
        if size>8192:raise ValueError('Record exceeds 8KiB')
        if self.last_mono is not None:
            if mono<self.last_mono:raise ValueError('Monotonic time reversed')
            if abs((utc-self.last_wall)-(mono-self.last_mono))>2*10**9:
                self.clock_trusted=False;self.clock_invalidated=True
                self._queue(self._record('clock_jump',{'previous_utc_ns':self.last_wall},mono,utc))
            else:self.clock_trusted=clock_trusted and not self.clock_invalidated
        self.last_wall=utc;self.last_mono=mono
        self.ring.append((mono,row,size));self.ring_used+=size
        while self.ring and (mono-self.ring[0][0]>self.pre or self.ring_used>self.ring_limit):
            old=self.ring.popleft();self.ring_used-=old[2]
            if mono-old[0]<=self.pre:self.ring_dropped+=1
        if not high_rate:self._queue(row)
        if self.active is not None:
            self.incidents.append(row)
            if mono>=self.active['until']:self.finish_incident(mono)
            elif self.ring_used>self.ring_limit:
                raise AssertionError('Ring bound violated')
            elif len(self.incidents)>=64:self._flush_incident()
        if self.pending_bytes>=128*1024:self.flush()
        return row

    def _queue(self,row):
        if self.pending_bytes>=128*1024:self.flush()
        self.pending.append(row);self.pending_bytes+=len(json.dumps(row,separators=(',',':')).encode())

    def trigger(self,code,mono,utc,details=None):
        if self.active is not None:
            if len(self.active['triggers'])<64:
                self.active['triggers'].append({'code':code,'mono_ns':mono,'details':details})
            else:self.active['merged_overflow']=self.active.get('merged_overflow',0)+1
            # Keep bounded post windows under fault storms; next trigger can
            # start another file, not pin a RAM window forever.
            self.active['until']=min(self.active_start+600*10**9,max(self.active['until'],mono+self.post))
            if mono-self.active.get('last_metadata_ns',0)>=10**9:
                self.active['last_metadata_ns']=mono;self._save_incident_metadata(False)
            return self.active['id']
        ident=uuid.uuid4().hex
        path=self.root/('incident-'+ident+'.amrl.partial')
        self._space(len(MAGIC)+65536,True)
        capture_mono=max(mono,self.last_mono or mono)
        self.active={'id':ident,'path':path.name,'start_ns':utc-self.pre,
                     'end_ns':utc+(capture_mono-mono)+self.post,'until':capture_mono+self.post,
                     'triggers':[{'code':code,'mono_ns':mono,'details':details}],
                     'pre_available_ns':min(self.pre,max(0,mono-self.ring[0][0])) if self.ring else 0,
                     'ring_overwritten':self.ring_dropped}
        self.active['last_metadata_ns']=mono
        self.active_start=capture_mono
        with path.open('xb') as f:f.write(MAGIC);f.flush();os.fsync(f.fileno())
        self._sync_directory()
        # Copy a late fault's lower-rate history into its own package. This
        # avoids deleting referenced continuous files before the incident ages.
        sources=[];low=mono-self.pre;high=capture_mono
        for name in self.db.execute("SELECT path FROM segments WHERE kind='continuous' AND corrupt=0 AND host_boot=? AND end_mono>=? AND end_mono-span_ns<=?",(self.host_boot,low,high)):
            sources.append(self.root/name[0])
        if self.stream_path:
            self.stream.flush();sources.append(self.stream_path)
        rows=[];used=0;faults=[];clipped=0
        for source in sources:
            try:
                for chunk in read_chunks(source):
                    for r in chunk:
                        if r.get('host_boot')==self.host_boot and low<=r['mono_ns']<=high:
                            size=len(json.dumps(r,separators=(',',':')).encode())
                            if used+size>self.ring_limit//2:clipped+=1;continue
                            rows.append(r);used+=size
            except (ValueError,OSError,zlib.error) as exc:faults.append({'file':source.name,'error':str(exc)[:160]})
        rows.extend(r for stamp,r,_ in self.ring if stamp>=low)
        rows.extend(r for r in self.pending if r['mono_ns']>=low)
        unique={}
        for row in rows:
            key=hashlib.sha256(json.dumps(row,sort_keys=True,separators=(',',':')).encode()).digest()
            unique.setdefault(key,row)
        self.incidents=sorted(unique.values(),key=lambda r:r['mono_ns'])
        self.active['pre_low_available_ns']=min(self.pre,max(0,mono-self.incidents[0]['mono_ns'])) if self.incidents else 0
        self.active['source_read_errors']=faults[:8]
        self.active['source_read_error_count']=len(faults);self.active['low_source_clipped_records']=clipped
        self._save_incident_metadata(False);self._flush_incident()
        return ident

    def _save_incident_metadata(self,complete):
        a=self.active
        a['post_complete']=bool(complete)
        meta=self._record('incident_metadata',dict(a),self.last_mono or self.active_start,self.last_wall or a['start_ns'])
        body=encode([meta]);self._space(len(body),True)
        with (self.root/a['path']).open('ab') as f:f.write(body);f.flush();os.fsync(f.fileno())
        self.db.execute('INSERT OR REPLACE INTO incidents VALUES(?,?,?,?,?,?)',
            (a['id'],a['start_ns'],a['end_ns'],a['path'],json.dumps(a),int(complete)))
        self.db.commit()

    def _flush_incident(self):
        if not self.incidents:return
        # Slice an entire pre-window; never make a single unbounded JSON chunk.
        chunks=[encode(self.incidents[i:i+64]) for i in range(0,len(self.incidents),64)]
        self._space(sum(map(len,chunks)),True)
        with (self.root/self.active['path']).open('ab') as f:
            for body in chunks:f.write(body)
            f.flush();os.fsync(f.fileno())
        self.incidents=[]

    def finish_incident(self,mono):
        if self.active is None:return
        self._flush_incident();old=self.root/self.active['path']
        closed=old.with_suffix('');old.rename(closed);self.active['path']=closed.name
        self._sync_directory()
        self.active['end_ns']=self.last_wall
        self.active['post_complete']=mono>=self.active['until']
        self._save_incident_metadata(self.active['post_complete'])
        self._index(closed,'incident');self.db.commit();self.active=None

    def flush(self):
        if not self.pending:return
        body=encode(self.pending);self._space(len(body)+len(MAGIC))
        first=self.pending[0]['utc_ns'];last=self.pending[-1]['utc_ns']
        if self.stream is None:
            self.stream_path=self.root/('continuous-'+uuid.uuid4().hex+'.amrl.partial')
            self.stream=self.stream_path.open('xb');self.stream.write(MAGIC);self.segment_id=first
        self.stream.write(body);self.stream.flush();os.fsync(self.stream.fileno())
        self.pending=[];self.pending_bytes=0
        if self.stream.tell()>=self.segment_bytes or last-self.segment_id>=self.segment_ns:
            self.close_segment()

    def close_segment(self):
        if self.stream is None:return
        self.stream.close();self.stream=None
        old=self.stream_path;closed=old.with_suffix('');old.rename(closed)
        self._sync_directory()
        self._index(closed);self.db.commit();self.stream_path=None

    def persist_evidence(self,boot,seq,packet,mono,utc):
        """Return ACK identity only after fsync + index commit, including duplicates."""
        if not isinstance(boot,str) or len(boot)!=16 or any(c not in '0123456789abcdef' for c in boot):
            raise ValueError('Invalid boot identity')
        if not 0<=seq<2**32 or len(packet)>512:raise ValueError('Invalid evidence')
        existing=self.db.execute('SELECT path FROM evidence WHERE boot=? AND seq=?',(boot,seq)).fetchone()
        if existing:
            rows=[row for chunk in read_chunks(self.root/existing[0]) for row in chunk]
            if not rows or rows[0]['data']['packet_hex']!=packet.hex():raise ValueError('Evidence identity collision')
            return (boot,seq)
        name=f'evidence-{boot}-{seq}.amrl';path=self.root/name
        row=self._record('firmware_evidence',{'boot':boot,'seq':seq,'packet_hex':packet.hex()},mono,utc)
        body=MAGIC+encode([row]);self._space(len(body),True)
        with path.open('wb') as f:f.write(body);f.flush();os.fsync(f.fileno())
        self._sync_directory()
        self._index(path,'evidence')
        self.db.execute('INSERT OR REPLACE INTO evidence VALUES(?,?,?)',(boot,seq,name));self.db.commit()
        return (boot,seq)

    def cleanup(self,utc,mono=None):
        if not self.clock_trusted and mono is None:return 0
        removed=0
        for name,end,end_mono,host in list(self.db.execute('SELECT path,end_ns,end_mono,host_boot FROM segments WHERE corrupt=0 AND end_ns IS NOT NULL')):
            proven=0
            if mono is not None:
                age=self.db.execute('SELECT age_ns,anchor_mono,host_boot FROM retained_age WHERE path=?',(name,)).fetchone()
                if age:
                    # Across RK reboots count only time positively observed;
                    # unknown off-time can lengthen retention, never shorten it.
                    proven=age[0]+(max(0,mono-age[1]) if age[2]==self.host_boot else 0)
                    self.db.execute('UPDATE retained_age SET age_ns=?,anchor_mono=?,host_boot=? WHERE path=?',
                        (proven,mono,self.host_boot,name))
            if proven<self.retention and (not self.clock_trusted or utc-end<self.retention):continue
            if self.active and name==self.active['path']:continue
            path=self.root/name
            if path==self.stream_path:continue
            path.unlink(missing_ok=True);self.db.execute('DELETE FROM segments WHERE path=?',(name,))
            self.db.execute('DELETE FROM incidents WHERE path=?',(name,));self.db.execute('DELETE FROM evidence WHERE path=?',(name,));removed+=1
            self.db.execute('DELETE FROM retained_age WHERE path=?',(name,))
        self.db.commit();return removed

    def export(self,destination,incident=None):
        """Writer is paused by caller; explicit destination outside history quota."""
        target=Path(destination).resolve()
        if target.is_relative_to(self.root.resolve()):raise ValueError('Export must be outside history directory')
        if target.exists():raise FileExistsError(target)
        self.flush();self.close_segment();self.db.commit()
        files=[p for p in self.root.rglob('*') if p.is_file() and not p.is_symlink() and p.name!='writer.lock']
        incident_info=None
        if incident:
            row=self.db.execute('SELECT path,triggers FROM incidents WHERE id=?',(incident,)).fetchone()
            if not row:raise ValueError('Unknown incident ID')
            incident_info=json.loads(row[1]);keep={row[0],'schema.json','status.json','firmware-identities.json'}
            for trigger in incident_info['triggers']:
                details=trigger.get('details') or {}
                if isinstance(details,dict) and 'boot' in details and 'sequence' in details:
                    evidence=self.db.execute('SELECT path FROM evidence WHERE boot=? AND seq=?',(details['boot'],details['sequence'])).fetchone()
                    if evidence:keep.add(evidence[0])
            files=[p for p in files if p.name in keep]
        manifest={str(p.relative_to(self.root)):file_sha256(p) for p in files}
        summary=json.dumps(incident_info,ensure_ascii=False,indent=2).encode() if incident_info else None
        if summary:manifest['incident-summary.json']=hashlib.sha256(summary).hexdigest()
        with tarfile.open(target,'x:gz') as tar:
            for path in files:tar.add(path,arcname=str(path.relative_to(self.root)),recursive=False)
            import io
            raw=json.dumps(manifest,ensure_ascii=False,indent=2).encode();info=tarfile.TarInfo('export-sha256.json');info.size=len(raw);tar.addfile(info,io.BytesIO(raw))
            if incident_info:
                info=tarfile.TarInfo('incident-summary.json');info.size=len(summary);tar.addfile(info,io.BytesIO(summary))
        return manifest

    def proven_coverage(self,mono):
        coverage=0
        for age,anchor,host,span in self.db.execute('''SELECT a.age_ns,a.anchor_mono,a.host_boot,s.span_ns
            FROM retained_age a JOIN segments s ON s.path=a.path WHERE s.kind='continuous' AND s.corrupt=0'''):
            duration=age+(max(0,mono-anchor) if host==self.host_boot else 0)
            coverage=max(coverage,duration+(span or 0))
        return coverage

    def close(self):
        if self.closed:return
        try:
            self.flush();self.close_segment()
            if self.active:self.finish_incident(self.last_mono)
        finally:
            if self.stream:self.stream.close();self.stream=None
            self.db.close();self.guard.close();self.closed=True
