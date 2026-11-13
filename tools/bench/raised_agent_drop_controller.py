#!/usr/bin/env python3
"""WSL侧掉线控制器：只终止既有amr-light-agent，不重连，不发布ROS命令。

等待发布端的本轮掉线请求，docker kill后独立截取10秒新增UDP。
与发布端一起运行；controller-file心跳必须保持新鲜才能开始短脉冲。
"""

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
import re
import subprocess
import time
from pathlib import Path


def offline_check(text):
    motors = [line for line in text.splitlines() if '[motor]' in line]
    last = motors[-5:]
    mechanisms = [line for line in text.splitlines() if '[mech]' in line][-5:]
    return dict(
        five_stationary_motor_records=len(last)==5 and all('| NOCMD ' in line and
            re.findall(r'\bvel=(-?\d+)',line)==['0','0'] for line in last),
        mechanisms_stationary=len(mechanisms)>=3 and all(
            re.findall(r'\bvel=(-?\d+)',line)==['0','0'] and
            re.findall(r'\btgt=(-?\d+)',line)==['0','0'] for line in mechanisms),
        fresh_motor_records=len(motors)>=5)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('drop-file','controller-file','udp-log','out'):
        parser.add_argument('--'+name,type=Path,required=True)
    args=parser.parse_args()
    if any(p.exists() for p in (args.drop_file,args.controller_file,args.out)):
        parser.error('需要新的实验文件，禁止重用旧掉线请求')
    def docker(*command):
        return subprocess.run(['docker',*command],check=True,text=True,capture_output=True,timeout=10).stdout.strip()
    if docker('inspect','--format','{{.State.Status}}','amr-light-agent')!='running':
        raise RuntimeError('Agent必须先处于running，控制器不启动Agent')
    if not args.udp_log.is_file():
        raise RuntimeError('独立UDP日志不存在')
    args.controller_file.parent.mkdir(parents=True,exist_ok=True)
    def status(state):
        tmp=args.controller_file.with_suffix('.tmp')
        tmp.write_text(json.dumps(dict(state=state,monotonic=time.monotonic())),encoding='utf-8')
        tmp.replace(args.controller_file)
    status('armed')
    print('ARMED: waiting for current drop request',flush=True)
    try:
        # Covers publisher launch/discovery (20s), static checks (2s), the
        # local start wait (120s), and operator/tool launch overhead.
        # The motion cap remains one second; this extends only idle waiting.
        deadline=time.monotonic()+180
        heartbeat=0
        while not args.drop_file.exists():
            if time.monotonic()>=deadline:
                raise RuntimeError('等待掉线请求超时，未操作Agent')
            if time.monotonic()-heartbeat>=.5:
                status('armed')
                heartbeat=time.monotonic()
            time.sleep(.005)
        request=json.loads(args.drop_file.read_text(encoding='utf-8'))
        if request.get('kind')!='drop_requested' or not 1<=request.get('last_seq',0)<=20:
            raise RuntimeError('非法掉线请求')
        requested=request['monotonic']
        offset=args.udp_log.stat().st_size
        kill_started=time.monotonic()
        response=docker('kill','amr-light-agent')
        state=docker('inspect','--format','{{json .State}}','amr-light-agent')
        stopped=time.monotonic()
        if json.loads(state)['Running']:
            raise RuntimeError('Agent未退出，不能记为掉线实验')
        status('dropped')
        print('AGENT EXITED: collecting independent UDP for 10 seconds',flush=True)
        time.sleep(10)
        with args.udp_log.open('rb') as source:
            source.seek(offset)
            udp=source.read().decode('utf-8',errors='replace')
        udp_path=args.out.with_suffix('.udp.txt')
        with udp_path.open('x',encoding='utf-8') as out:
            out.write(udp)
        checks=offline_check(udp)
        result=dict(request=request,kill_started_at=kill_started,agent_exit_observed_at=stopped,
            request_to_exit_observed_s=stopped-requested,docker_response=response,
            docker_state=json.loads(state),checks=checks,passed=all(checks.values()),
            limitation='TTL100ms仍保留；UDP约1Hz，只证明断线后持续停车，不证明精确时延或单独归因')
        with args.out.open('x',encoding='utf-8') as out:
            json.dump(result,out,ensure_ascii=False,indent=2)
        status('finished' if result['passed'] else 'failed')
        print(json.dumps(dict(passed=result['passed'],checks=checks),ensure_ascii=False),flush=True)
        if not result['passed']:
            raise RuntimeError('独立UDP断线停车证据不足；禁止自动重试')
    except Exception:
        status('failed')
        raise


if __name__=='__main__':
    main()
