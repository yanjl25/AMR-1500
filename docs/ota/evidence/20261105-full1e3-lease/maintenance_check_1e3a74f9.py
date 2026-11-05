"""Bounded stationary candidate upload check; no STAGE, reset, ROS or motion."""
import argparse,hashlib,json,os,subprocess,sys,time
from pathlib import Path
sys.path.insert(0,'/home/neardi/amr_ota/releases/a085e290fd5c/tools')
from ota_tcp import Device,ENTER_MAINTENANCE,MAINTENANCE_STATUS,BEGIN,DATA,ABORT
p=argparse.ArgumentParser();p.add_argument('--phase',choices=['idle','full','interrupt','cancel'],required=True);p.add_argument('--execute',action='store_true',required=True);p.add_argument('--output',required=True);a=p.parse_args()
package=Path('/home/neardi/amr_ota/checks/maintenance-1e3a74f9.pkg').read_bytes()
assert hashlib.sha256(package).hexdigest()=='c9ccdadf53987017378173493398d68e507b92bd07265d64fb5668223fa915ca'
log=Path(a.output).open('x');started=time.monotonic()
def record(event,**values):
 row=dict(event=event,phase=a.phase,elapsed_s=time.monotonic()-started,**values)
 log.write(json.dumps(row)+'\n');log.flush();os.fsync(log.fileno());print(json.dumps(row),flush=True)
def cli(command,*args,data=None):
 cmd=['docker','exec','-i','--user','1000:1000','amr_ota','python3','/opt/amr_ota/ota_tcp.py','call',command,*args]
 begin=time.monotonic();r=subprocess.run(cmd,input=data,capture_output=True,timeout=150)
 if r.returncode:
  record('command_failed',command=command,exit=r.returncode,stdout=r.stdout.decode(),stderr=r.stderr.decode())
  raise RuntimeError('No retry: '+command+' failed')
 v=json.loads(r.stdout);record('command_ok',command=command,duration_s=time.monotonic()-begin,result=v);return v
def compatible(q):
 assert q['active_version']==0x1e3a74f9 and q['active_crc32']==0x085c08ce and q['capabilities']==27
 assert q['persistent_state']==1 and q['candidate_bytes']==0
try:
 record('started',package_bytes=len(package),package_sha256=hashlib.sha256(package).hexdigest())
 if a.phase=='idle':
  d=Device('192.168.58.100',8890,20)
  try:
   compatible(d.query())
   for delay in (.25,1.25,2.0):
    time.sleep(delay);q=d.query();compatible(q);record('idle_same_connection_query_ok',delay_s=delay,result=q)
  finally:d.close()
  record('PASS_idle_connection_no_mutating_command')
 elif a.phase=='full':
  compatible(cli('query'));m=cli('enter');assert m['maintenance_state']==1 and m['eligible']
  job=cli('transfer','--stdin','--unsigned-lab',data=package);assert job['state']=='verified'
  m=cli('maintenance-status');assert m['maintenance_state']==1 and m['owner_session'] and not m['busy']
  compatible(cli('query'))
  j=cli('abort','--task',job['task'],'--sha256',job['sha256']);assert j['state']=='aborted'
 else:
  d=Device('192.168.58.100',8890,60)
  try:
   compatible(d.query());m=d.request(ENTER_MAINTENANCE,sequence=0);assert m['maintenance_state']==1
   record('raw_enter',result=m)
   b=d.request(BEGIN,package[:64],sequence=0);assert b['received']==0
   record('raw_begin',result=b)
   d.sequence=1;b=d.request(DATA,package[64:320],offset=0);assert b['received']==256
   record('raw_first_data',result=b)
   if a.phase=='cancel':
    b=d.request(ABORT);record('raw_abort',result=b)
    m=d.request(MAINTENANCE_STATUS,sequence=0);assert m['maintenance_state']==1
    record('abort_retains_active_inhibit',result=m)
  finally:d.close()
  record('raw_connection_closed_no_zero_or_motion_sent')
 if a.phase!='idle':
  m=cli('maintenance-status');assert m['maintenance_state']==2 and m['owner_session']
  record('disconnect_retains_fault_inhibit',result=m)
  m=cli('exit');assert m['maintenance_state']==3 and m['recovery_required']==1 and not m['owner_session']
  record('PASS_candidate_only_no_activation_no_motion_local_recovery_still_required')
except BaseException as e:
 record('FAILED_no_retry_no_automatic_recovery',error=str(e));raise
finally:log.close()
