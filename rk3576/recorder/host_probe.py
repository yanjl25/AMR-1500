"""Read-only host procfs probe. No Docker socket, commands, signals or secrets."""
from pathlib import Path
import re
import shutil


class HostProbe:
    def __init__(self,proc='/host/proc'):
        self.proc=Path(proc);self.previous=None;self.agents=[];self.agent_at=0;self.scan_complete=False

    def collect(self,mono_ns,disk_root):
        result={'mono_ns':mono_ns,'proc_available':self.proc.is_dir(),'agents':self.agents,
                'agent_scan_complete':self.scan_complete}
        try:
            cpu=list(map(int,(self.proc/'stat').read_text().splitlines()[0].split()[1:9]))
            current=(sum(cpu),cpu[3]+cpu[4]);old=self.previous;self.previous=current
            result['cpu_valid']=bool(old and current[0]>old[0])
            result['cpu_busy_permille']=1000*((current[0]-old[0])-(current[1]-old[1]))//(current[0]-old[0]) if result['cpu_valid'] else 0
            memory={}
            for line in (self.proc/'meminfo').read_text().splitlines():
                key,value=line.split(':',1)
                if key in ['MemTotal','MemAvailable','MemFree']:memory[key]=int(value.split()[0])*1024
            result['memory_bytes']=memory
            result['load_average']=[float(x) for x in (self.proc/'loadavg').read_text().split()[:3]]
            net={}
            for line in (self.proc/'net/dev').read_text().splitlines()[2:]:
                interface,fields=line.split(':',1);values=list(map(int,fields.split()))
                net[interface.strip()]={'rx_bytes':values[0],'rx_errors':values[2],'rx_drops':values[3],
                    'tx_bytes':values[8],'tx_errors':values[10],'tx_drops':values[11]}
            result['network']=net
            if mono_ns-self.agent_at>=10**10:
                found=[];result['agent_scan_complete']=True
                for count,path in enumerate(self.proc.iterdir()):
                    if count>=4096:result['agent_scan_complete']=False;break
                    if not path.name.isdecimal():continue
                    try:
                        if (path/'comm').read_text().strip()!='micro_ros_agent':continue
                        stat=(path/'stat').read_text().rsplit(')',1)[1].split()
                        group=(path/'cgroup').read_text()[:1024]
                        container=re.search(r'[0-9a-f]{64}',group)
                        found.append({'pid':int(path.name),'start_ticks':int(stat[19]),
                            'container_id':container.group() if container else None})
                    except (OSError,IndexError,ValueError):result['agent_scan_complete']=False
                self.agents=found;self.agent_at=mono_ns;result['agents']=found
                self.scan_complete=result['agent_scan_complete']
        except (OSError,ValueError,IndexError) as exc:result['probe_error']=type(exc).__name__+': '+str(exc)
        disk=shutil.disk_usage(disk_root);result['disk_free_bytes']=disk.free;result['disk_total_bytes']=disk.total
        return result
