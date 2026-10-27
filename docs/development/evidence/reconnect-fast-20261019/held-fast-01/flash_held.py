"""One authorized image flash, only with current held-ESTOP zero-motion log."""
import hashlib,re,subprocess,sys,time
from pathlib import Path
folder=Path(__file__).resolve().parent
firmware=folder.parents[1];workspace=firmware.parent
image=firmware/'build/reconnect_fast_pc_20261019/amr_firmware.hex'
assert hashlib.sha256(image.read_bytes()).hexdigest()=='3d977a64f9806a709287d4d7e2b87d4eaa6dadd9e3a28fd016a5cd38f1eda274'
log=firmware/'build/rotate_monitor_restore_20261019/udp-afternoon.log'
assert 0<=time.time()-log.stat().st_mtime<5,'UDP log stale'
with log.open('rb') as stream:
    stream.seek(max(0,log.stat().st_size-16000));tail=stream.read().decode('utf-8',errors='replace')
amr=[line for line in tail.splitlines() if '[amr]' in line][-1]
assert int(re.search(r'\bdi=([0-9A-Fa-f]+)',amr).group(1),16)&0x80,'Hardware ESTOP not held'
assert 'mv=0' in amr and 'wd_bad=0' in amr
motor=[line for line in tail.splitlines() if '[motor]' in line][-1]
mechanism=[line for line in tail.splitlines() if '[mech]' in line][-1]
assert motor.count('vel=0')==2 and mechanism.count('vel=0')==2 and mechanism.count('tgt=0')==2
out=workspace/'docs/rotate-action-captures/20261019/reconnect-fast-01/flash.log'
assert not out.exists(),'Do not repeat/overwrite a flash attempt'
out.parent.mkdir(parents=True,exist_ok=True)
agent_check=subprocess.run(['wsl','-d','Ubuntu','-u','root','--','docker','inspect','amr-light-agent','--format','{{.State.Running}}'],capture_output=True,text=True,timeout=10)
assert agent_check.returncode==0 and agent_check.stdout.strip()=='false','Agent must stay stopped during flash'
print('Preflight: held ESTOP, zero axes, current logs and approved HEX match; flashing once',flush=True)
cmd=[sys.executable,'-m','pyocd','flash','--no-config','-u','48FE52963630','-t','stm32f407zetx',
     '-O','auto_unlock=false','-e','sector',str(image)]
result=subprocess.run(cmd,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True,timeout=90)
out.write_text(result.stdout,encoding='utf-8')
print(result.stdout,flush=True)
assert result.returncode==0,f'Flash failed: {result.returncode}; no auto retry'
