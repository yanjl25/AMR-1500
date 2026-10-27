import getpass,json,shlex
from pathlib import Path
import paramiko
fw=Path(__file__).resolve().parents[2];out=Path(__file__).resolve().parent
c=paramiko.SSHClient();c.load_host_keys(str(fw/'build/rk-inspection-20261021/known_hosts'));c.set_missing_host_key_policy(paramiko.RejectPolicy())
p=getpass.getpass('RK SSH password (not stored): ');c.connect('192.168.58.2',username='neardi',password=p,timeout=10,allow_agent=False,look_for_keys=False);del p
d={}
def run(k,cmd):
 i,o,e=c.exec_command(cmd,timeout=30);v=o.read().decode('utf-8','replace');err=e.read().decode('utf-8','replace');rc=o.channel.recv_exit_status();d[k]=dict(command=cmd,stdout=v,stderr=err,rc=rc);(out/'process-audit.json').write_text(json.dumps(d,ensure_ascii=False,indent=2)+'\n',encoding='utf-8');print(k,rc,v[:5500],err[:200],flush=True)
try:
 run('host_identity',"date -u; hostname; ip -4 -o addr show; cat /proc/sys/kernel/random/boot_id; docker context show; docker info --format '{{.Name}} {{.DockerRootDir}}'; ps -C micro_ros_agent -o pid,ppid,lstart,etimes,args")
 run('container_identity',"docker inspect ros2_humble_arm64 --format '{{.Id}} Started={{.State.StartedAt}} Finished={{.State.FinishedAt}} RestartCount={{.RestartCount}} Status={{.State.Status}} HostPID={{.State.Pid}}'; docker top ros2_humble_arm64 -eo pid,ppid,lstart,args | head -16")
 run('docker_recent_events',"docker events --since 2h --until \"$(date -u +%Y-%m-%dT%H:%M:%SZ)\" --filter container=ros2_humble_arm64 --filter event=start --filter event=restart --filter event=die --filter event=stop")
 run('agent_lifecycle',"docker logs ros2_humble_arm64 2>&1 | grep -E 'Root.cpp.*(create_client|delete_client)|establish_session|create_participant|pid \\[|Starting logging' | tail -50")
 run('node_lists', 'docker exec amr_debug /bin/bash -c '+shlex.quote('ros2 node list --no-daemon --spin-time 4; ros2 topic info /wheel/odom --verbose --no-daemon --spin-time 3; ros2 topic info /motion_cmd --verbose --no-daemon --spin-time 3'))
finally:c.close()
