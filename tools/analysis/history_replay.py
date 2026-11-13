"""Replay captured read-only ROS JSONL through the real recorder, never publish."""

# Resolve both the grouped repository layout and flat exported tool bundles.
from pathlib import Path as _AMR_ToolPath
import sys as _AMR_tool_sys
_AMR_TOOLS_DIR = _AMR_ToolPath(__file__).resolve().parent
if (_AMR_TOOLS_DIR.parent / '_tool_entry.py').is_file():
    _AMR_TOOLS_DIR = _AMR_TOOLS_DIR.parent
if str(_AMR_TOOLS_DIR) not in _AMR_tool_sys.path:
    _AMR_tool_sys.path.insert(0, str(_AMR_TOOLS_DIR))

import argparse
import json
from pathlib import Path
import sys
import time
sys.path.insert(0,str(_AMR_TOOLS_DIR.parent))
from rk3576.recorder.engine import Engine

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('capture',type=Path);p.add_argument('output',type=Path)
    p.add_argument('--seconds',type=float,default=1800)
    p.add_argument('--fault-at',type=float,default=900,help='Synthetic marker for measuring a full pre/post window')
    a=p.parse_args()
    if a.output.exists():raise ValueError('Use a new output directory; existing history is never overwritten')
    e=Engine(a.output,host_proc='/nonexistent-offline-replay')
    start=None;last=0;tick=1000000000;count=0;begin=time.monotonic();incident=None
    try:
        with a.capture.open(encoding='utf-8') as source:
            for line in source:
                row=json.loads(line).get('record')
                if not row or 'rk_monotonic_s' not in row:continue
                if start is None:start=row['rk_monotonic_s']
                stamp=1000000000+int((row['rk_monotonic_s']-start)*1e9)
                if stamp<last:continue
                if stamp-1000000000>a.seconds*1e9:break
                while tick<=stamp:
                    e.tick(tick,1700000000000000000+tick);tick+=20000000
                e.ingest(row['topic'],row['data'],stamp,1700000000000000000+stamp,'capture-unavailable')
                if incident is None and stamp-1000000000>=a.fault_at*1e9:
                    incident=e.store.trigger('offline_capacity_marker',stamp,1700000000000000000+stamp)
                last=stamp;count+=1
        e.store.flush();e.store.close_segment()
        continuous=sum(x.stat().st_size for x in a.output.glob('continuous-*'))
        duration=(last-1000000000)/1e9
        incident_row=e.store.db.execute('SELECT path,complete FROM incidents WHERE id=?',(incident,)).fetchone()
        incident_bytes=(a.output/incident_row[0]).stat().st_size if incident_row else 0
        report={'source':str(a.capture),'input_messages':count,'duration_s':duration,
            'continuous_bytes':continuous,'compressed_bytes_per_second':continuous/max(duration,1),
            'seven_day_continuous_projection_gib':continuous/max(duration,1)*604800/1024**3,
            'synthetic_90_second_incident_bytes':incident_bytes,
            'synthetic_incident_post_complete':bool(incident_row and incident_row[1]),
            'seven_day_100_incidents_per_day_projection_gib':incident_bytes*700/1024**3,
            'replay_wall_s':time.monotonic()-begin,'queue_drops':e.queue_drops,
            'capacity_drops':e.capacity_drops,'not_seven_day_hardware_acceptance':True}
        e.status(last,1700000000000000000+last)
    finally:e.close()
    (a.output/'replay-result.json').write_text(json.dumps(report,indent=2),encoding='utf-8')
    print(json.dumps(report,indent=2))

if __name__=='__main__':main()
