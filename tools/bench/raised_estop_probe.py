#!/usr/bin/env python3
"""架空50mm/s硬件急停：最多8秒/160条，TTL100ms；需现场按住急停。

急停输入首次被观察后不再发布非零，维持只读检查3秒。
没有机构指令、不清锁存；未在运动中观测急停不判通过。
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
import secrets
import time
from pathlib import Path
from raised_wheel_probe import guard

SPEED = 50
PERIOD = .05
MAX_FRAMES = 160
MAX_SECONDS = 8.0


def start_requested(path, token):
    if not path.exists():
        return False
    request=json.loads(path.read_text(encoding='utf-8-sig'))
    if request.get('token') != token or request.get('action') != 'start':
        raise RuntimeError('开始请求不属于当前预检会话')
    return True


def motion_evidence(rows, started, observed_at):
    moving=[r for r in rows if started<=r['monotonic']<observed_at and
            r['velocity_valid'] and 20<=r['left_mm_s']<=80 and 20<=r['right_mm_s']<=80]
    if len(moving)<5 or observed_at-moving[-1]['monotonic']>.15:
        raise RuntimeError('急停前缺少足够且近期的双轮实际转动证据')
    return len(moving)


class EmergencySettle:
    def __init__(self, observed_at):
        self.observed_at = observed_at
        self.negative_at = None
        self.exec_after_settle = None

    def observe(self, drive, arrival, now):
        if min(drive['left_mm_s'], drive['right_mm_s']) < -20:
            raise RuntimeError('急停后反向轮速超过20mm/s实验边界')
        if min(drive['left_mm_s'], drive['right_mm_s']) < -2:
            if self.negative_at is None:
                self.negative_at = arrival
            if now - self.negative_at >= .1:
                raise RuntimeError('急停后负轮速连续达到100ms')
        else:
            self.negative_at = None
        if now - self.observed_at >= .3:
            if any(abs(drive[k]) > 2 for k in ('left_mm_s','right_mm_s')):
                raise RuntimeError('急停观测300ms后未持续保持近零')
            if self.exec_after_settle is None:
                self.exec_after_settle = drive['last_exec_seq']
            elif self.exec_after_settle != drive['last_exec_seq']:
                raise RuntimeError('急停稳定后执行历史改变')


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out',type=Path,required=True)
    parser.add_argument('--ready-file',type=Path,help='本地面板状态文件，与start-file配对')
    parser.add_argument('--start-file',type=Path,help='本地面板倒计时后的开始请求')
    args=parser.parse_args()
    if bool(args.ready_file) != bool(args.start_file):
        parser.error('ready-file和start-file必须配对')
    if args.ready_file and (args.ready_file.exists() or args.start_file.exists()):
        parser.error('开始门文件已存在，必须使用新的实验路径，不能重用旧开始信号')
    import rclpy
    from rclpy.qos import QoSProfile,ReliabilityPolicy,DurabilityPolicy
    from amr_msgs.msg import MotionCommand, SystemStatus, SafetyState, MechanismState
    args.out.parent.mkdir(parents=True,exist_ok=True)
    with args.out.open('x',encoding='utf-8',buffering=1) as output:
        rclpy.init()
        node=rclpy.create_node('amr_raised_estop_probe')
        qos=QoSProfile(depth=10,reliability=ReliabilityPolicy.BEST_EFFORT,durability=DurabilityPolicy.VOLATILE)
        latest,arrivals,rows,counts={},{},[],{}
        baseline=None
        seq=0
        started=None
        estop=None
        finished=False
        token=secrets.token_hex(16)
        last_status_at=0.0

        def status(phase, detail=''):
            nonlocal last_status_at
            if args.ready_file is None:
                return
            args.ready_file.parent.mkdir(parents=True,exist_ok=True)
            temporary=args.ready_file.with_suffix('.tmp')
            temporary.write_text(json.dumps(dict(token=token,state=phase,detail=detail),ensure_ascii=False),encoding='utf-8')
            temporary.replace(args.ready_file)
            last_status_at=time.monotonic()

        def record(kind,**fields):
            row=dict(kind=kind,monotonic=time.monotonic(),**fields)
            output.write(json.dumps(row,ensure_ascii=False,default=int)+'\n')
            return row

        def received(kind,message):
            fields={k:getattr(message,k) for k in message.get_fields_and_field_types()}
            fields={k:list(v) if hasattr(v,'__len__') and not isinstance(v,str) else v for k,v in fields.items()}
            latest[kind]=fields
            arrivals[kind]=time.monotonic()
            counts[kind]=counts.get(kind,0)+1
            row=record(kind,**fields)
            if kind=='drive':
                rows.append(row)

        subscriptions=[node.create_subscription(cls,'/'+topic,
                      lambda msg,kind=kind:received(kind,msg),qos)
            for kind,topic,cls in (('drive','system_status',SystemStatus),('safety','safety_state',SafetyState),
                                  ('mechanism','mechanism_state',MechanismState),('system','system_status',SystemStatus))]
        pub=node.create_publisher(MotionCommand,'/motion_cmd',qos)

        def check():
            nonlocal estop
            now=time.monotonic()
            if started is not None and estop is None and latest['safety']['di_bits'] & 0x80:
                estop=EmergencySettle(arrivals['safety'])
                record('emergency_observed',last_sent_seq=seq,safety=latest['safety'],
                       drive=latest['drive'],note='PC输入观测，非物理触点动作时刻')
                print('EMERGENCY OBSERVED: nonzero refresh stopped',flush=True)
                status('emergency','已观察急停，停止非零刷新；保持按钮按下')
            guard(latest,arrivals,now,baseline,seq,stopping=estop is not None,estopped=estop is not None)
            if estop is not None:
                estop.observe(latest['drive'],arrivals['drive'],now)
            if node.count_publishers('/motion_cmd')!=1 or not pub.get_subscription_count():
                raise RuntimeError('运动发布者不唯一或STM32订阅丢失')

        def spin(seconds):
            deadline=time.monotonic()+seconds
            while time.monotonic()<deadline:
                rclpy.spin_once(node,timeout_sec=.01)
                check()

        def send(speed,stop=False):
            nonlocal seq
            if not stop and estop is not None:
                raise RuntimeError('急停观测后禁止发布非零')
            seq+=1
            msg=MotionCommand()
            msg.seq=seq
            msg.stamp.sec,msg.stamp.nanosec=divmod(node.get_clock().now().nanoseconds,1000000000)
            msg.valid_for_ms=200 if stop else 100
            msg.linear_mm_s=speed
            msg.angular_mrad_s=0
            msg.mode=0 if stop else 1
            msg.enable=not stop
            record('sent',seq=seq,speed=speed,mode=msg.mode,enable=msg.enable,ttl_ms=msg.valid_for_ms)
            pub.publish(msg)

        try:
            deadline=time.monotonic()+20
            while time.monotonic()<deadline:
                rclpy.spin_once(node,timeout_sec=.1)
                if len(latest)==4 and pub.get_subscription_count() and node.count_publishers('/motion_cmd')==1:
                    break
            guard(latest,arrivals,time.monotonic(),None,0)
            if any(latest['drive'][k]!=0 for k in ('left_mm_s','right_mm_s','feedback_linear_mm_s','feedback_angular_mrad_s')):
                raise RuntimeError('预检速度必须为零')
            baseline=dict(latest['system'])
            if baseline['accepted_commands']!=0 or baseline['rejected_commands']!=0:
                raise RuntimeError('需要人工重启后无历史命令的板卡')
            spin(2)
            if any(r[k]!=0 for r in rows for k in ('left_mm_s','right_mm_s')):
                raise RuntimeError('预检未连续静止')
            record('baseline',**baseline)
            record('limits',speed=50,max_seconds=8,max_nonzero_frames=160,ttl_ms=100)
            if args.ready_file:
                status('ready','只读预检完成，点击本地开始按钮后5秒倒计时')
                print('READY: waiting for local countdown start request; wheels remain stopped',flush=True)
                deadline=time.monotonic()+120
                while time.monotonic()<deadline:
                    spin(.1)
                    if start_requested(args.start_file,token):
                        record('local_start_accepted')
                        break
                    if time.monotonic()-last_status_at>=.5:
                        status('ready','等待本地按钮；非零发布尚未开始')
                else:
                    raise RuntimeError('本地开始等待120秒超时，未开始运动')
                # Recheck all physical and software conditions after countdown.
                check()
            started=time.monotonic()
            status('moving','运动开始：看到两轮转动约1秒后按住急停')
            print('MOTION START: press and hold emergency after observing rotation',flush=True)
            while seq<MAX_FRAMES and time.monotonic()<started+MAX_SECONDS and estop is None:
                due=started+seq*PERIOD
                spin(max(0,due-time.monotonic()))
                check()
                if estop is not None or time.monotonic()>=started+MAX_SECONDS:
                    break
                if time.monotonic()-due>PERIOD:
                    raise RuntimeError('发送调度延后，停止刷新')
                send(SPEED)
                if time.monotonic()-last_status_at>=.5:
                    status('moving','50mm/s运动中，请按住急停；8秒上限')
            if estop is None:
                raise RuntimeError('8秒内未观测硬件急停，不判通过')
            moving_count=motion_evidence(rows,started,estop.observed_at)
            spin(3)
            recent=[r for r in rows if r['monotonic']>=time.monotonic()-.5]
            if len(recent)<10 or any(abs(r[k])>2 for r in recent for k in ('left_mm_s','right_mm_s')):
                raise RuntimeError('急停后未获得连续有效近零反馈')
            h=latest['system']
            if not (h['light_state_valid'] and h['light_last_send_ok'] and h['light_tx_errors']==baseline['light_tx_errors'] and
                    h['light_target_rgb']==[255,0,0]*4 and h['light_mode']==[3]*4 and h['light_freq_hz']==[2]*4):
                raise RuntimeError('未确认急停红色2Hz闪烁')
            finished=True
            record('finished',counts=counts,latest=latest,nonzero_sent=seq,moving_samples=moving_count,
                   emergency_observed_at=estop.observed_at,
                   limitation='仅架空实验；PC输入观测不代表精确触点或安全停车时延')
            print('PASS: emergency during actual rotation, zero speed and latch/red blink retained',flush=True)
            status('finished','记录通过，车轮反馈近零；保持急停直到通知释放')
        except Exception as error:
            record('failed',error=str(error),latest=latest)
            status('failed',str(error))
            raise
        finally:
            if started is not None and not finished:
                try:
                    send(0,stop=True)
                    rclpy.spin_once(node,timeout_sec=.05)
                except Exception as error:
                    record('cleanup_stop_failed',error=str(error))
            node.destroy_node()
            rclpy.shutdown()


if __name__=='__main__':
    main()
