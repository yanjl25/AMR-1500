"""ROS-independent plan and guards for the EMPTY-LOAD six-step demo."""

# Resolve both the grouped repository layout and flat exported tool bundles.
from pathlib import Path as _AMR_ToolPath
import sys as _AMR_tool_sys
_AMR_TOOLS_DIR = _AMR_ToolPath(__file__).resolve().parent
if (_AMR_TOOLS_DIR.parent / '_tool_entry.py').is_file():
    _AMR_TOOLS_DIR = _AMR_TOOLS_DIR.parent
if str(_AMR_TOOLS_DIR) not in _AMR_tool_sys.path:
    _AMR_tool_sys.path.insert(0, str(_AMR_TOOLS_DIR))

from dataclasses import dataclass
from collections import deque
import math


class DemoError(RuntimeError):
    pass


class CommandProgress:
    """Supervise current-phase receive/execute acknowledgements, not a reject tally.

    Firmware still discards old/invalid packets without refreshing its 150ms TTL.
    300ms host observation window covers the 100ms status publication interval;
    it does not extend any firmware command's lifetime.
    """
    def __init__(self, now):
        self.began = now
        self.sent = deque(maxlen=512)

    def record(self, seq, now):
        self.sent.append((seq, now))

    def check(self, system, now):
        require(now >= self.began, '指令监督时钟倒退')
        if now - self.began < .3:
            return
        require(system.get('command_tracking_valid'), '底盘指令回执无效')
        times = dict(self.sent)
        for key in ('last_rx_seq', 'last_exec_seq'):
            stamp = times.get(system.get(key))
            require(stamp is not None and 0 <= now-stamp < .3,
                    f'底盘新鲜指令受理/执行回执缺失：{key}')


def require(condition, message):
    if not condition:
        raise DemoError(message)


def wrap(angle):
    return (angle + math.pi) % (2 * math.pi) - math.pi


@dataclass(frozen=True)
class DemoConfig:
    distance_m: float = .5
    linear_m_s: float = .1
    angular_rad_s: float = .2
    lift_um_s: int = 10000
    rotate_mdeg_s: int = 30000

    def validate(self):
        require(all(math.isfinite(x) for x in (self.distance_m, self.linear_m_s,
                                               self.angular_rad_s)), '参数必须为有限数')
        require(.1 <= self.distance_m <= 2, '演示单程距离范围0.1～2米')
        require(.02 <= self.linear_m_s <= .1, '演示线速度范围0.02～0.1m/s')
        require(.05 <= self.angular_rad_s <= .2, '演示角速度范围0.05～0.2rad/s')
        require(500 <= self.lift_um_s <= 10000, '顶升速度范围500～10000µm/s')
        require(1000 <= self.rotate_mdeg_s <= 30000, '本演示托盘速度范围1～30°/s')


def describe(cfg):
    cfg.validate()
    return [f'前进{cfg.distance_m:g}米', f'后退{cfg.distance_m:g}米',
            '底盘原地逆时针一圈', '托盘顶升至上限位（72mm端点）',
            '托盘逆时针一圈（三段120°）', '托盘下降至下限位（0mm端点）']


def tray_targets(continuous_mrad):
    """Positive targets force CCW; zero's shortest route is only 120 degrees.
    Three short segments avoid 0/180-degree tie ambiguity and illegal +360000.
    """
    # The public range ends at 359000mdeg. Quantize to whole degrees so headings
    # such as 359.5deg never generate an illegal 359500 target (error <=0.5deg).
    start = (round(continuous_mrad * 180 / math.pi / 1000) * 1000) % 360000
    return [(start + offset) % 360000 for offset in (120000, 240000, 360000)]


def check_tray_turn(start_mrad, end_mrad):
    travel = (end_mrad - start_mrad) / 1000
    require(abs(travel - 2 * math.pi) <= math.radians(6),
            f'托盘累计转角不是逆时针一圈：{math.degrees(travel):.2f}°')


def limit_complete(state, upper):
    bit = 1 if upper else 2
    require(state['limit_valid_bits'] & 3 == 3, '上下限位有效性不足')
    require(state['limit_bits'] & 3 != 3, '上下限位同时触发')
    return bool(state['limit_bits'] & bit and state['lift_status_valid'] and
                state['lift_state'] == 1 and state['lift_homed'] and state['lift_valid'])


def check_states(latest, now, *, moving='none', need_lift=True, required_endpoint=None, need_rotate=True):
    ttls = {'system': .5, 'safety': .5, 'mechanism': .5, 'battery': 1., 'odom': .5}
    for key, ttl in ttls.items():
        require(key in latest, f'缺少状态：{key}')
        require(0 <= now - latest[key][0] < ttl, f'状态过期/未来：{key}')
    y, s, m, b = [latest[key][1] for key in ('system', 'safety', 'mechanism', 'battery')]
    require(s['data_valid'] and not s['safety_latches'] and not s['di_bits'] & 0xb0,
            '急停/防撞/BMS锁存或安全输入无效')
    require(y['agent_online'] and y['health_valid'] and not y['watchdog_unhealthy_count'],
            'Agent离线或健康异常')
    require(y['velocity_valid'] and y['velocity_age_ms'] < 100 and
            y['odom_valid'] and y['odom_age_ms'] < 100 and not y['odom_fault'] and
            y['odom_time_synced'] and y['odom_publishing'], '底盘反馈/里程计/时间同步无效')
    require(b['data_valid'] and b['bms_online'] and not b['charging'] and b['pack_ma'] >= 0,
            'BMS不可用或正在充电')
    require(m['lift_status_valid'] and m['rotate_status_valid'] and
            not m['lift_fault_code'] and not m['rotate_fault_code'], '机构反馈或故障异常')
    require(m['limit_valid_bits'] & 3 == 3 and m['limit_bits'] & 3 != 3,
            '上下限位无效或同时触发')
    if moving not in ('chassis', 'stopping'):
        require(y['left_mm_s'] == y['right_mm_s'] == 0, '非请求车轮发生运动')
    if moving != 'lift':
        require(m['lift_state'] == 1, '非请求顶升发生运动')
    if moving != 'rotate':
        require(m['rotate_state'] == 1, '非请求托盘旋转发生运动')
    if need_rotate:
        require(m['rotate_homed'] and m['rotate_valid'], '先完成旋转中心回零')
    if need_lift:
        require(m['lift_homed'] and m['lift_valid'], '先完成顶升下端HOME')
    if required_endpoint is not None:
        require(limit_complete(m, required_endpoint), '非请求顶升离开应保持的端点')


class OdomProgress:
    """Continuous signed displacement/yaw, using producer times, never wall waits."""
    def __init__(self, odom, *, turn=False, direction=1):
        require(direction in (-1, 1), '方向无效')
        self.start = dict(odom)
        self.previous = dict(odom)
        self.turn, self.direction = turn, direction
        self.yaw = self.peak = self.progress = 0.

    def update(self, odom):
        for key in ('x', 'y', 'yaw', 'stamp'):
            require(math.isfinite(odom[key]), '里程计非有限值')
        old = self.previous
        dt = odom['stamp'] - old['stamp']
        if dt == 0:
            require(all(odom[k] == old[k] for k in ('x', 'y', 'yaw')),
                    '相同里程计时间戳出现不同位置')
            return self.progress
        require(0 < dt < .5, '里程计时间倒退/中断')
        require(math.hypot(odom['x'] - old['x'], odom['y'] - old['y']) <= .2 * dt + .01,
                '里程计位置跳变或实际速度超出演示包络')
        step = wrap(odom['yaw'] - old['yaw'])
        require(abs(step) <= .35 * dt + .01, '里程计角度跳变/超速')
        self.yaw += step
        dx, dy = odom['x'] - self.start['x'], odom['y'] - self.start['y']
        if self.turn:
            require(math.hypot(dx, dy) < .1, '原地转向中心漂移超过0.1米')
            self.progress = self.yaw
        else:
            heading = self.start['yaw']
            require(abs(-dx * math.sin(heading) + dy * math.cos(heading)) < .1,
                    '直行横向偏移超过0.1米')
            require(abs(self.yaw) < .15, '直行航向偏差超过0.15rad')
            self.progress = self.direction * (dx * math.cos(heading) + dy * math.sin(heading))
        require(self.progress >= self.peak - (.04 if self.turn else .02), '实际运动方向反向')
        self.peak = max(self.peak, self.progress)
        self.previous = dict(odom)
        return self.progress


def check_result(axis, result, target):
    require(result['reason'] == 0 and result['outcome'] == 2, f'{axis}动作失败：{result}')
    require(all(result[k] for k in ('homed', 'position_valid', 'stopped_confirmed',
                                   'holding_verified')), f'{axis}缺少原点/位置/停车/保持证据')
    if axis == 'lift':
        require(abs(result['final_height_um'] - target * 1000) <= 10000, '顶升终点超差')
    else:
        error = (result['final_angle_mdeg'] - target + 180000) % 360000 - 180000
        require(abs(error) <= 3000, '托盘旋转终点超差')
