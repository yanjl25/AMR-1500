"""Create a standalone RK message-source handoff; never touches a target or sends ROS commands."""

# Resolve both the grouped repository layout and flat exported tool bundles.
from pathlib import Path as _AMR_ToolPath
import sys as _AMR_tool_sys
_AMR_TOOLS_DIR = _AMR_ToolPath(__file__).resolve().parent
if (_AMR_TOOLS_DIR.parent / '_tool_entry.py').is_file():
    _AMR_TOOLS_DIR = _AMR_TOOLS_DIR.parent
if str(_AMR_TOOLS_DIR) not in _AMR_tool_sys.path:
    _AMR_tool_sys.path.insert(0, str(_AMR_TOOLS_DIR))

import hashlib
import json
import re
import shutil
import zipfile
from pathlib import Path

ROOT = _AMR_TOOLS_DIR.parent
BUNDLE = ROOT.parent / 'deliverables/RK消息接口交接包-0.4.0-20261021-918f99a3'
SOURCE = ROOT / 'ros_msgs/amr_msgs'
MESSAGES = ['MechanismCommand', 'FirmwareDiagnostics', 'LightCommand', 'SafetyState',
            'MechanismState', 'BatteryState', 'SystemStatus']
DOCS = ['LightCommand.md', 'WheelOdometry.md', 'SafetyState.md', 'MechanismState.md',
        'BatteryState.md', 'SystemStatus.md', '接口规划.md']

GUIDE = '''# RK消息接口交接说明（0.4.0）

本包交给RK3576业务开发同事，ROS 2 Humble；对应已烧录STM32固件0.4.0、interface_version=400、build_id=0x918f99a3。只含接口源码、说明、构建/只读工具，不含固件、Agent、旧Action或任何自动运动程序。接入由RK同事在业务源码工程完成，本包未修改RK业务。

## 1. 先构建，再引用

在有ROS 2 Humble、colcon、C/C++编译器及Python ROS工具的Linux环境解压；目录名有中文时仍需正确加引号。需要ament_cmake、rosidl_default_generators、rosidl_default_runtime、builtin_interfaces；运行只读工具还需rclpy、rosidl_runtime_py、geometry_msgs、nav_msgs和rmw_fastrtps_cpp。当前RK调试镜像已具备这些依赖，本包不自动安装系统软件。

```bash
cd "RK消息接口交接包-0.4.0-20261021-918f99a3"
sha256sum -c SHA256SUMS
bash rk3576/build_interfaces.sh
source rk3576/env.sh
python3 rk3576/check_interfaces.py
ros2 interface show geometry_msgs/msg/Twist
ros2 interface show amr_msgs/msg/MechanismCommand
```

脚本使用独立build/rk_sdk_0_4_0，不覆盖现有业务install。也可将ros_msgs/amr_msgs复制到业务工作区src后由同事正常colcon构建，并在业务包声明amr_msgs、geometry_msgs及需要的nav_msgs依赖。C++使用amr_msgs/msg/mechanism_command.hpp、geometry_msgs/msg/twist.hpp；Python使用from amr_msgs.msg import MechanismCommand以及from geometry_msgs.msg import Twist。检查实际加载路径和版本，避免同时source旧0.3.0 overlay。不同架构均从源码构建，不复制Windows或STM32静态库到RK。

## 2. 正式接口清单

所有下列Topic使用Best Effort / Volatile。业务发布者采用KEEP_LAST深度1；收到新目标时写完整消息，不能把旧上游目标当新输入持续重发。状态接收者按各域有效位、源年龄及自身接收超时判断有效性，不能只检查数值是否为0。

|Topic|方向|消息类型|频率/说明|
|---|---|---|---|
|/cmd_vel|RK→STM32|geometry_msgs/msg/Twist|约10Hz，linear.x m/s前进正、angular.z rad/s俯视逆时针正，其余分量必须0|
|/mechanism_cmd|RK→STM32|amr_msgs/msg/MechanismCommand|约10Hz，lift_velocity m/s上升正、rotate_velocity rad/s托盘相对车体逆时针正|
|/light_cmd|RK→STM32|amr_msgs/msg/LightCommand|可选业务灯命令，SET/CLEAR/租期，本地安全灯优先|
|/wheel/odom|STM32→RK|nav_msgs/msg/Odometry|最高50Hz、静止实测约20Hz；odom→base_link，STM32不发TF|
|/mechanism_state|STM32→RK|amr_msgs/msg/MechanismState|50Hz，两轴实际速度、高度/连续角、限位/参考与独立有效位|
|/safety_state|STM32→RK|amr_msgs/msg/SafetyState|20Hz，本地保护和锁存|
|/battery_state|STM32→RK|amr_msgs/msg/BatteryState|5Hz，电流正负方向及独立年龄见字段说明；不是sensor_msgs/BatteryState|
|/system_status|STM32→RK|amr_msgs/msg/SystemStatus|10Hz，FSM/Agent/灯遥测，不再带旧轮速和seq回执|
|/firmware_diagnostics|STM32→RK|amr_msgs/msg/FirmwareDiagnostics|1Hz，400/build_id、启动、命令接收及故障/资源诊断|

完整字段以ros_msgs/amr_msgs/msg/*.msg为准；当前说明见同目录MechanismState.md、SystemStatus.md、SafetyState.md、BatteryState.md、LightCommand.md、WheelOdometry.md和接口规划.md。只用这7个自定义msg；/motion_cmd、MotionCommand、/lift和/rotate Action均已移除，不兼容旧同名状态布局。

## 3. RK控制实现约定

- 两路速度分别约10Hz发布，STM32分别连续300ms未收到有效帧清目标停车。只保留Agent连接不能代替命令刷新。Twist不增加seq/stamp/TTL，也未承诺端到端防重放。
- 机构每帧是两轴完整快照：例如顶升停止、旋转继续时填lift_velocity=0及当前rotate_velocity。一轴NaN/Inf导致整个机构帧拒绝并清双轴缓存；不支持的Twist分量非0也拒绝。零速保留本地停止保持能力，不等于断使能或抱闸已闭合。
- 当前冻结空载联调限幅：底盘线速度±0.1m/s、角速度±0.2rad/s；顶升±0.01m/s；旋转±100°/s（±1.745329252rad/s）。这是当前包的限制，不是最终产品1.8m/s、200°/s能力承诺；有限超限值被限幅。
- RK不做机构HOME/位置/到位动作。STM32满足安全/BMS/驱动/本地IN03许可后，先向下顶升回零，再逆时针旋转找中心。READY=4且motion_allowed等条件满足后才受理外部速度；HOME中外部帧丢弃，不排队执行。
- 故障或参考失效后，排故并IN03确认，STM32重新完整回零。Agent重连不续跑旧目标、不自动发HOME。普通命令超时恢复后需新有效帧。
- 机构反馈单位：速度m/s及rad/s，高度m，角度rad；托盘角度相对车体且连续累计，跨360°不清零。位置需referenced与对应valid为真。未回零时高度/角度默认0不是有效零点；顶升实际速度映射也可能无效。
- 托盘对地保持由RK计算相对车体的反向角速度；整车姿态估计、坐标变换、TF和传感器融合归RK。不能将/NED_odometry改名替代/wheel/odom；前者来自RK惯导驱动，不来自STM32。

仅说明调用写法（不会自动执行，也未提供自动运动脚本）：

```python
from geometry_msgs.msg import Twist
from amr_msgs.msg import MechanismCommand
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                 durability=DurabilityPolicy.VOLATILE)
# 在业务Node中创建正式Publisher，再由业务定时器约10Hz发布当前有效目标。
# chassis_pub = self.create_publisher(Twist, '/cmd_vel', qos)
# mechanism_pub = self.create_publisher(MechanismCommand, '/mechanism_cmd', qos)
chassis = Twist()                 # 所有未使用分量保持0
mechanism = MechanismCommand()    # 每帧同时设置两轴；默认均为0
```

## 4. 只读接机及当前阻塞

RK仅复用ros2_humble_arm64中的现有Agent（UDP8888），不要再启动Agent。网络域0、rmw_fastrtps_cpp；env.sh选择配套UDP-only配置。当前容器amr_debug可直接docker exec -it amr_debug /bin/bash，其SDK已经加载。

```bash
source rk3576/env.sh
python3 tools/amr_debug_monitor.py --build-id 0x918f99a3 --seconds 70 --out readonly-first.jsonl
```

监视器只订阅，先核对400/build_id及推进的uptime再订阅新版状态；同名输出拒绝覆盖。它不检查完整ROS图唯一性，因此不能单独作为运动放行依据。

**当前待处理：同一Agent残留旧客户端实体，发现两个/amr_drive和两个/wheel/odom发布端。** 在急停保持的停止状态协调重启既有Agent，待新STM32重连后复核一个节点/一个里程计发布端、旧/motion_cmd和机构Action消失，再做低速集成。重启前需与RK同事协调；本包不执行重启，不改业务启动脚本。仅重启调试容器或清CLI缓存不能清理Agent实体。

```bash
ros2 node list --no-daemon --spin-time 3
ros2 topic info /wheel/odom --verbose --no-daemon --spin-time 3
ros2 topic info /cmd_vel --verbose --no-daemon --spin-time 3
ros2 topic list --include-hidden-topics --no-daemon --spin-time 3
```

原始四电机诊断的TPDO缓存不代表静止车轮当前SDO值；有效位0不可当零速。轮式快照/里程计在TPDO陈旧时使用100ms内SDO606C/6063。轮60FF约2s轮询，不能要求100ms目标有效位一直为1。1Hz诊断不能证明精确300ms机械停车时间。

## 5. 交付验收范围

同版本7msg已在实际RK ARM64构建/导入，并通过隔离ROS消息序列化检查；当前HEX烧录及完整读回匹配，70秒急停保持只读接机已执行。保留四轮/机构采样来源限制及上面的图残留问题；回零、速度运动、300ms停车和故障恢复新版板测未执行。满载、落地精度和对地朝向保持也未验收。本包新打包的检查只验证源码对应关系、引用、归档内容和校验和，不冒充重新构建业务或运动验证。

manifest.json记录当前板上版本、消息摘要、验证边界；checks中有对应冻结验证与本次只读/图排查摘要。SHA256SUMS为LF格式Linux可直接检查；压缩包旁的.zip.sha256用于校验ZIP本身。本包解压后无需接车即可构建和检查接口。
'''

CHECK = '''"""Only import/inspect installed interfaces; no ROS node, Agent or publisher."""
from pathlib import Path
import xml.etree.ElementTree as ET
from ament_index_python.packages import get_package_share_directory
from amr_msgs import msg
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
names = %r
share = Path(get_package_share_directory('amr_msgs'))
version = ET.parse(share / 'package.xml').findtext('version')
assert version == '0.4.0', (share, version)
for name in names:
    cls = getattr(msg, name)
    assert cls.get_fields_and_field_types()
assert dict(msg.MechanismCommand.get_fields_and_field_types()) == {'lift_velocity':'double','rotate_velocity':'double'}
assert 'command_seq' not in msg.SystemStatus.get_fields_and_field_types()
assert not hasattr(msg, 'MotionCommand'), 'Old SDK overlay is still loaded'
print('PASS: amr_msgs 0.4.0, seven custom messages + Twist/Odometry; no ROS node created')
print('Loaded package:', share)
'''

def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()

def main():
    if BUNDLE.exists() or BUNDLE.with_name(BUNDLE.name + '.zip').exists():
        raise SystemExit('Refusing to overwrite an existing handoff; use a new bundle identity')
    (BUNDLE / 'ros_msgs/amr_msgs/msg').mkdir(parents=True)
    frozen = json.loads((ROOT.parent / 'deliverables/velocity-topics-0.4.0-20261021-918f99a3/source-manifest.json').read_text(encoding='utf-8'))['files']
    for name in ['CMakeLists.txt', 'package.xml'] + ['msg/' + n + '.msg' for n in MESSAGES]:
        src = SOURCE / name
        assert digest(src) == frozen['ros_msgs/amr_msgs/' + name], name
        shutil.copy2(src, BUNDLE / 'ros_msgs/amr_msgs' / name)
    for name in DOCS:
        text = (SOURCE / name).read_text(encoding='utf-8-sig')
        if name == '接口规划.md':
            text = text.split('## 0.3.0历史规划')[0]
        text = re.sub(r'\]\(\.\./\.\./(?:docs|rk3576)/[^)]+\)', '](../../交接说明.md)', text)
        (BUNDLE / 'ros_msgs/amr_msgs' / name).write_text(text, encoding='utf-8', newline='\n')
    for name in ['rk3576/build_interfaces.sh', 'rk3576/env.sh', 'tools/amr_debug_monitor.py', 'tools/fastdds_udp_only.xml']:
        dest = BUNDLE / name
        dest.parent.mkdir(parents=True, exist_ok=True)
        dest.write_text((ROOT / name).read_text(encoding='utf-8-sig'), encoding='utf-8', newline='\n')
    (BUNDLE / 'rk3576/check_interfaces.py').write_text(CHECK % MESSAGES, encoding='utf-8', newline='\n')
    (BUNDLE / '交接说明.md').write_text(GUIDE, encoding='utf-8', newline='\n')
    checks = BUNDLE / 'checks'
    checks.mkdir()
    for src, target in [('debug-env-target-20261021/ARM64-isolated.json', 'ARM64-isolated.json'),
                        ('debug-env-target-20261021/summary.json', 'target-readonly-summary.json'),
                        ('graph-audit-20261021/summary.json', 'graph-audit-summary.json')]:
        shutil.copy2(ROOT / 'docs/development/evidence' / src, checks / target)
    manifest = {'schema':1, 'date':'2026-10-21', 'package':'amr_msgs', 'version':'0.4.0',
                'interface_version':400, 'firmware_build_id':'0x918f99a3',
                'firmware_hex_sha256':'6fb494dcc2a37beda6acfe2d2f6e0c37c78f61e0c390619783a1b137a7718702',
                'message_count':7, 'messages':MESSAGES,
                'message_sha256':{n:digest(BUNDLE / 'ros_msgs/amr_msgs/msg' / (n+'.msg')) for n in MESSAGES},
                'excluded':['legacy MotionCommand','Lift/Rotate actions','Agent','firmware binaries','automatic motion scripts'],
                'verification':'Same generation inputs as ARM64-verified SDK; target held-ESTOP readonly done; motion/recovery not run; Agent legacy entities unresolved',
                'business_modified':False, 'bundle_includes_derived_current_only_docs':True}
    (BUNDLE / 'manifest.json').write_text(json.dumps(manifest,ensure_ascii=False,indent=2)+'\n',encoding='utf-8')
    sums=''.join(f'{digest(p)}  {p.relative_to(BUNDLE).as_posix()}\n' for p in sorted(BUNDLE.rglob('*')) if p.is_file())
    (BUNDLE / 'SHA256SUMS').write_text(sums,encoding='utf-8',newline='\n')
    archive=BUNDLE.with_name(BUNDLE.name + '.zip')
    with zipfile.ZipFile(archive,'w',zipfile.ZIP_DEFLATED) as z:
        for p in sorted(BUNDLE.rglob('*')):
            if p.is_file():z.write(p,p.relative_to(BUNDLE.parent).as_posix())
    with zipfile.ZipFile(archive) as z:
        assert z.testzip() is None
        for p in BUNDLE.rglob('*'):
            if p.is_file():assert z.read(p.relative_to(BUNDLE.parent).as_posix())==p.read_bytes()
        assert not any('/action/' in n or n.endswith('/MotionCommand.msg') for n in z.namelist())
    for p in BUNDLE.rglob('*.md'):
        for dest in re.findall(r'\]\(([^)]+)\)',p.read_text(encoding='utf-8')):
            if '://' not in dest and not dest.startswith('#'):
                assert (p.parent / dest.split('#')[0]).exists(), (p,dest)
    archive.with_name(archive.name+'.sha256').write_text(f'{digest(archive)}  {archive.name}\n',encoding='utf-8',newline='\n')
    print(json.dumps({'bundle':str(BUNDLE),'zip':str(archive),'sha256':digest(archive),'files':sum(p.is_file() for p in BUNDLE.rglob('*')),'status':'packaged_and_archive_verified'},ensure_ascii=False))

if __name__=='__main__':main()
