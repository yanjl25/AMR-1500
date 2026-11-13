"""架空RK联调精简检查；只有本地窗口点击倒计时后才发命令。

固定一次：零速→50mm/s,+50mrad/s最多1秒→STOP→旋转HOME→顶升HOME
→顶升10mm/0mm→旋转+90°/0°。无自动重试；无清锁存/重启/Agent管理。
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
from pathlib import Path
import secrets
import time
from amr_function_demo import Demo
from amr_demo_plan import DemoConfig, CommandProgress, check_states, require


class HandoffBench(Demo):
    def __init__(self,args):
        super().__init__(args,DemoConfig(lift_um_s=10000,rotate_mdeg_s=30000))
        self.need_lift=False
        self.need_rotate=False
        self.token=secrets.token_hex(16)

    def guard(self,moving='none'):
        check_states(self.latest,time.monotonic(),moving=moving,need_lift=self.need_lift,
                     need_rotate=self.need_rotate,required_endpoint=None)
        y=self.latest['system'][1]
        require(y['fsm_valid'] and y['fsm'] in (3,4),'启动监督未READY/RUNNING')
        if self.uptime is not None:
            require((y['uptime_ms']-self.uptime)%2**32<2**31,'MCU重启')
        self.uptime=y['uptime_ms']
        require(self.node.count_publishers('/motion_cmd')==1,'存在其他底盘命令源')
        if time.monotonic()-self.sample_at>=.2:
            self.sample_at=time.monotonic()
            self.samples.append(dict(at=self.sample_at,states={k:v[1] for k,v in self.latest.items()}))

    def panel(self,state,detail):
        temporary=self.args.ready_file.with_suffix('.tmp')
        temporary.write_text(json.dumps(dict(state=state,detail=detail,token=self.token)),encoding='utf-8')
        temporary.replace(self.args.ready_file)

    def stop_chassis(self,checked=True,tracker=None):
        stable=None
        until=time.monotonic()+6
        # One STOP owns one revision while alternating wheel-zero submissions
        # complete. Flooding new STOP revisions every 10ms prevents their
        # two-side execution acknowledgement from ever completing.
        msg=self.command_type()
        self.seq=self.seq%0xffffffff+1
        msg.seq=self.seq;msg.stamp=self.node.get_clock().now().to_msg()
        msg.valid_for_ms=200;msg.mode=0;msg.enable=False
        msg.linear_mm_s=msg.angular_mrad_s=0
        self.pub.publish(msg);self.sent.append(self.seq)
        acknowledged=False
        while time.monotonic()<until:
            self.spin(.01,'stopping',checked)
            y=self.latest['system'][1]
            fresh=time.monotonic()-self.latest['system'][0]<.5
            acknowledged=acknowledged or (fresh and y.get('command_tracking_valid') and
                y.get('last_rx_seq')==self.seq and y.get('last_exec_seq')==self.seq)
            if (fresh and y['velocity_valid'] and
                y['left_mm_s']==y['right_mm_s']==0):
                stable=stable or time.monotonic()
                if time.monotonic()-stable>=.5:
                    require(not checked or acknowledged,'STOP未观察到本次双轮执行回执')
                    return
            else:stable=None
        raise RuntimeError('STOP后未确认持续零速')

    def short_arc(self):
        began=time.monotonic()
        progress=CommandProgress(began)
        responded=False
        while time.monotonic()-began<1:
            self.send_velocity(.05,.05)
            progress.record(self.seq,time.monotonic())
            self.spin(.01,'chassis')
            y=self.latest['system'][1]
            progress.check(y,time.monotonic())
            require(abs(y['left_mm_s'])<=120 and abs(y['right_mm_s'])<=120,'轮速超出本轮包络')
            require(abs(y['feedback_angular_mrad_s'])<=200,'角速度超出本轮包络')
            responded=responded or (y['feedback_linear_mm_s']>20 and y['feedback_angular_mrad_s']>10)
            if time.monotonic()-began>.3:
                require(y['feedback_linear_mm_s']>=-10 and y['feedback_angular_mrad_s']>=-20,'方向持续相反')
        self.stop_chassis()
        require(responded,'未看到组合速度响应，不自动重试')

    def run_check(self):
        try:
            require(all(c.wait_for_server(timeout_sec=15) for c in self.clients.values()),'双Action未发现')
            self.spin(3,checked=False)
            self.guard()
            self.seq=self.latest['system'][1]['last_rx_seq']
            self.business_id=self.args.first_action_id
            require(not self.args.start_file.exists(),'开始文件已存在')
            end=time.monotonic()+600
            while time.monotonic()<end:
                self.panel('ready','架空精简检查：组合速度1秒后STOP、两轴HOME、顶升10/0mm、旋转90/0°')
                if self.args.start_file.exists():
                    request=json.loads(self.args.start_file.read_text(encoding='utf-8'))
                    require(request.get('token')==self.token and request.get('action')=='start','开始令牌不匹配')
                    break
                self.spin(.1)
            else:raise RuntimeError('本地开始窗口超时，未发命令')
            self.spin(.2)
            self.armed=True
            self.panel('running','检查已启动；异常请按物理急停')
            self.stop_chassis()
            self.event('zero_and_stop_verified')
            self.short_arc()
            self.event('short_arc_and_stop_verified')
            self.action('rotate',0,home=True)
            self.need_rotate=True
            self.action('lift',0,home=True)
            self.need_lift=True
            self.action('lift',10,require_lift_endpoint=False)
            self.action('lift',0)
            self.action('rotate',90000)
            self.action('rotate',0)
            self.spin(5)
            self.event('handoff_check_completed')
            self.panel('done','精简检查完成，各轴已停；等待现场确认')
        except (Exception,KeyboardInterrupt) as exc:
            self.event('handoff_check_aborted',reason=str(exc) or type(exc).__name__)
            if self.armed:self.cleanup()
            self.panel('aborted','本轮已中止；请核对静止，异常立即按急停')
            raise
        finally:
            self.save()
            for client in self.clients.values():client.destroy()
            self.node.destroy_node()
            self.ros.shutdown()


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--execute',action='store_true')
    p.add_argument('--out',type=Path)
    p.add_argument('--ready-file',type=Path)
    p.add_argument('--start-file',type=Path)
    p.add_argument('--first-action-id',type=int,default=200000)
    args=p.parse_args()
    if not args.execute:
        print(__doc__);print('仅预览，未导入ROS或发送命令。');return
    require(args.out and args.ready_file and args.start_file,'需提供日志及本地开始文件')
    require(not args.out.exists() and not args.start_file.exists(),'拒绝覆盖旧实验')
    args.out.parent.mkdir(parents=True,exist_ok=True)
    HandoffBench(args).run_check()


if __name__=='__main__':main()
