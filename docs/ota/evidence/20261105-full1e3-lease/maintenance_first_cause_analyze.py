import argparse,json
from pathlib import Path
p=argparse.ArgumentParser();p.add_argument('capture');p.add_argument('--out',required=True);a=p.parse_args()
rows=json.loads(Path(a.capture).read_text(encoding='utf-8'));events=[]
def age(now,stamp):
 delta=(now-stamp)&0xffffffff
 return delta if delta<0x80000000 else None
for row in rows:
 f=row.get('ota_maintenance_board.c/first_fault') or row.get('first_ota_fault')
 storage=row.get('ota_tcp_board.c/storage') or row.get('ota_storage')
 if not f or not f['valid']:continue
 tr=f['transition'];inp=tr['input'];now=(inp['now_ms']*1000)&0xffffffff
 ev={'captured_ms':f['captured_ms'],'first_source':tr['source'],'first_reason':tr['reason'],'owner':tr['owner_session'],'input':inp,'supervisor_input':f['supervisor_input'],'startup_stamp_age_us':age(now,f['startup']['stamp']),'startup_permits':f['startup']['decision']['permits'],'safety':f['safety'],'motors':[],'first_byte_failure':storage.get('first_byte_failure') if storage else None}
 for role,m in enumerate(f['motors']):
  ev['motors'].append({'role':role,'online':m['online'],'status_word':m['status_word'],'faults':m['faults'],'fb_seen':m['fb_seen'],'velocity_raw':m['velocity'],'velocity_sdo_seen':m['velocity_sdo_seen'],'velocity_sdo':m['velocity_sdo'],'target_seen':m['target_cmd_seen'],'target':m['target_cmd'],'ages_us':{k:age(now,m[k]) for k in ['last_sw','last_alive','last_fb','last_velocity_sdo','last_target_cmd']}})
 if ev not in events:events.append(ev)
out=Path(a.out)
with out.open('x',encoding='utf-8') as f:json.dump({'frozen_events':events,'note':'IO/link source uses last Supervisor input, not newly sampled at IO failure; no retrospective inference from ordinary sequential live reads.'},f,indent=2)
print(json.dumps({'frozen_events':len(events),'output':str(out)}))
