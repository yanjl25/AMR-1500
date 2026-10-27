> 当前部署（2026-10-22）：RK业务与调试SDK已更新0.4.1 / 401，STM32已烧录并完整读回0x3a2da044。保留架空1m/s与CAN诊断配置；60秒急停保持只读实收通过。新版字段、安装位置、限制与回退资料见[本次记录](../docs/development/状态消息字段简化-2026-10-22.md#同日部署与烧录完成)。以下旧版部署记录仅供追溯。

> 2026-10-22 源码接口已更新到0.4.1 / 401：机构/安全状态字段拆分、删除轴ROS时间戳。新构建使用`rk_sdk_0_4_1`及`amr-debug:0.4.1`；下文0.4.0版本、镜像ID和板测记录是冻结历史，不能视为0.4.1部署/验证证明。迁移见[字段变更记录](../docs/development/状态消息字段简化-2026-10-22.md)。

# RK3576接机与只读调试（0.4.0）

2026-10-22当前板上为架空专用0x18b2bd59，普通接口包仍0.4.0：±0.02/0.5/1m/s六段已完成，实测与范围见[最新记录](../docs/development/11-开发交付与验证记录.md#velocity-topics-delivery)。同一手动入口`bash ~/amr_velocity_test.sh --execute`逐段START；`--readonly`使用专用身份，默认无参数仅打印计划。当前新启动周期待本地确认/回零、许可0；amr_debug已停止，本次复核未重启它。以下918f99a3部署为普通联调冻结记录，其monitor清单不能直接用于专用固件。

2026-10-21：容器已改名`amr_debug`，ROS/SDK环境及用户组名称已修复，直接进入Bash即可使用ROS。0.4.0 / 0x918f99a3已烧录并完整读回，通过70秒急停保持只读接机限定范围检查；尚未执行新版HOME、速度、停车和恢复板测。原业务/雷达容器及唯一Agent保持不变。详见[最新交付](../docs/development/11-开发交付与验证记录.md#velocity-topics-delivery)与[实测总结](../docs/development/evidence/debug-env-target-20261021/summary.json)。

最新源码主机55/55、UDP-only隔离ROS及ARM构建通过，0.4.0 / 0x918f99a3离线验证包和manifest已冻结；旧fb40b06b候选不再使用。最新RK镜像包含配套SDK/监视器及UDP-only配置，真实新固件急停保持只读接机已完成，运动仍待验证。用户明确本轮不修改RK业务，生产者由负责RK的同事开发。

## 当前RK部署

- 目录：`/home/neardi/amr-debug/0.4.0-20261021-918f99a3-env-d569ad22`。
- 固定镜像：`amr-debug:0.4.0-918f99a3-env-d569ad22`；通用标签`amr-debug:0.4.0`也已指向它，完整镜像ID见部署记录。
- 使用目录内`rk3576/debug/compose.debug.yaml`加`compose.deployed.yaml`，独立项目`amr-debug`。部署overlay固定镜像并要求记录目录所属UID/GID；本机核实为`1000:1000`。当前空闲终端服务另叠加`compose.console.yaml`，容器名`amr_debug`；真实域只读监视已完成，默认仍保持空闲。
- 原镜像保留为`amr-debug:before-env-d569ad22`。回退只调整独立调试部署的image；不操作整车业务或Agent。使用固定overlay时须调整该overlay的image，单独恢复通用标签不会改变它。

从当前部署目录接机时，在下方运行环境变量外增加`AMR_DEBUG_UID=$(id -u)`、`AMR_DEBUG_GID=$(id -g)`；Compose命令同时提供两个`-f`文件。手动启动监视前核对当前现场及匹配版本，隔离测试中的模拟build_id=123不是真实MCU身份。

## 一键启动和进入终端（推荐）

RK已安装`/home/neardi/amr_debug.sh`快捷入口，保留兼容别名`/home/neardi/amr-debug.sh`，实际脚本位于上述目录的`rk3576/debug/amr-debug.sh`。它自动读取冻结manifest、选用固定镜像/独立Compose项目，并按记录目录实际UID/GID设置权限。

```bash
bash ~/amr_debug.sh start     # 启动空闲容器；重复执行复用同一服务
bash ~/amr_debug.sh shell     # 进入终端，自动加载ROS/SDK/UDP-only
bash ~/amr_debug.sh check     # 检查SDK与用户环境，不创建ROS节点
bash ~/amr_debug.sh status    # 查看状态
bash ~/amr_debug.sh stop      # 只停止调试服务，保留记录
```

直接进入已运行容器也已验证，无需再次手工source：

```bash
docker exec -it amr_debug /bin/bash
ros2 topic list --no-daemon --spin-time 3
```

`ros-env.sh`加载`/opt/ros/humble/setup.bash`和`/opt/amr_sdk/install/setup.bash`。账户实际名为`amr_debug`，当前UID/GID为1000:1000。其他机器需在构建时传入`AMR_DEBUG_UID`/`AMR_DEBUG_GID`与运行、记录目录属主一致，不能只改Compose数字用户而遗漏镜像账户。

不带参数等同`start`。在shell中输入`exit`只退出终端，常驻容器继续运行；本脚本未配置RK开机自启。容器默认仅运行`sleep infinity`，不启动Agent、监视器、业务或运动发布程序，交互Bash由系统及用户启动文件加载统一环境，非交互Bash通过BASH_ENV加载。

需要显式只读监视时使用`bash ~/amr_debug.sh monitor 60`（1～86400秒，默认60秒）。它复用已运行容器，自动创建新的`records/readonly-*.jsonl`，输出文件不覆盖。已完成一次70秒实板采集；今后每次观察仍须版本门控，未收到匹配诊断而非0退出不代表接机通过。终端中的人工ROS命令由操作者负责，脚本不会拦截用户在终端自行运行的程序。

仓库或新部署目录可以直接执行`bash rk3576/debug/amr-debug.sh ...`；有`compose.deployed.yaml`时自动叠加。没有根manifest的仓库工作区须显式设置匹配的`AMR_FIRMWARE_BUILD_ID`。完整案例范围见[启动验证](../docs/development/evidence/rk-debug-launcher-20261021/summary.json)。

## 同名节点与两种里程计（2026-10-21实查）

当前ROS图仍有两个`/amr_drive`：同一既有Agent保留旧Action客户端实体，新版Topic客户端同时存在；不是调试容器又运行一个Agent。旧`/motion_cmd`及Action存在不能作为新版仍支持旧接口的依据。当前只排查、未重启；运动集成前应协调在停止状态仅重启既有Agent清理并复核一个节点、一个`/wheel/odom`发布端以及旧接口消失。不要用修改节点名掩盖残留。

`/wheel/odom`来自STM32轮式编码器，`odom`→`base_link`。2026-10-21旧版实收约20Hz；2026-10-26修订将静止位置补采加快，发布目标统一50Hz，`0x1df18440`已烧录并完整回读；供电恢复后板上静止观测约49.3Hz、典型20ms，RK订阅端实收待确认。`/NED_odometry`由FDILink惯导节点`/ahrs_bringup`注册，NED通常表示北/东/地向下坐标惯导输出。后者此前12秒检查无消息且发现时无订阅者，实际载荷/有效条件未确认，不能代替轮式里程计或仅通过改名直接混用。[完整排查与证据](../docs/development/11-开发交付与验证记录.md#velocity-topics-delivery)。

## 本版本边界

- 底盘使用原生/cmd_vel Twist；托盘使用/mechanism_cmd双轴速度。正常上电/NRST在自检及Agent在线后本地顺序回零，状态就绪后才受理外部速度；异常或急停恢复仍需IN03。RK控制时按10Hz刷新，停止发布满300ms后对应通道速度自动清零，属于正常停车，不报警、不丢回零参考、不要求IN03；新命令可直接受理。显式零速可立即开始停车，不必等待300ms。真实Agent失联保护仍独立生效。
- 顶升速度单位m/s，上限0.01m/s（10mm/s）；0.1会限幅，不是0.1mm/s。`rotate_angle`输出[0,2π)，0为回零扫描所得磁铁中心，算法计算角差需按周期处理；内部编码器仍连续累计。
- /mechanism_state及/system_status布局变化，必须用0.4.0 SDK。没有/lift、/rotate外部Action；旧六步演示拒绝新版SDK。原始0.3.0冻结固件/工具只作回退资料。
- amr-debug只运行只读监视，复用amr-base里的Agent，不发布运动命令，不新增Agent。PC默认SSH到RK使用它；不依赖PC加入ROS域。当前未改RK业务程序，安装目录不能代替业务开发源码。

## 构建与使用独立调试容器

从firmware仓库根目录或保留ros_msgs、tools、rk3576结构的交付根目录执行。此Compose作为独立项目运行，不和原主Compose合并，避免相对路径以原文件目录重新解释。最终固件冻结后，人工将核对过的build_id设置为AMR_FIRMWARE_BUILD_ID；当前不要取过时候选自动启动监视。

```bash
# RK本次复用已有ARM64 ROS镜像；另机可选官方Humble镜像。
docker build -f rk3576/debug/Dockerfile --build-arg ROS_IMAGE=my-ros2-humble-arm64:latest -t amr-debug:0.4.0 .
# 先根据最终冻结清单设置AMR_FIRMWARE_BUILD_ID，例如0x开头的8位十六进制标识。
: "${AMR_FIRMWARE_BUILD_ID:?请先设置最终冻结并核对过的固件build_id}"
export AMR_DEBUG_RECORDS="$PWD/records"
export AMR_DEBUG_UID=$(id -u)
export AMR_DEBUG_GID=$(id -g)
export AMR_DEBUG_RECORD_NAME="readonly-$(date +%Y%m%d-%H%M%S).jsonl"
export AMR_DEBUG_SECONDS=60
mkdir -p "$AMR_DEBUG_RECORDS"
docker compose -p amr-debug -f rk3576/debug/compose.debug.yaml --profile debug run --rm --no-deps amr-debug
```

也可在设置运行变量后使用Compose build。设置build_id不表示MCU已经烧录该版本。

镜像SDK位于/opt/amr_sdk/install。host网络、ROS_DOMAIN_ID=0、rmw_fastrtps_cpp与现有Agent一致，调试进程使用包内UDP-only配置避免跨容器SHM干扰；只读根文件系统，只有记录目录可写，临时日志在tmpfs。容器使用记录目录所属UID/GID，保留cap_drop=ALL和no-new-privileges；不能通过放宽目录到777或添加特权解决写入。工具先只订阅新/firmware_diagnostics；收到400、指定build_id及推进的uptime后才订阅旧版可能同名异布局的状态。错版本、重复/倒退或3秒断流会关闭这些订阅；旧固件阶段等待诊断并以非0退出，不能解释成新版接机通过。

记录是JSONL：接收单调时刻、Topic和原始字段，末行包含数量。重复同一输出路径会拒绝覆盖。本轮已完成至少60秒实板记录、源年龄/频率、资源与静止检查，反馈来源限定见最新交付；1Hz诊断不能证明精确停车延迟。

停止独立调试项目使用同一个`-p amr-debug -f rk3576/debug/compose.debug.yaml`定向操作；禁止在原业务Compose上执行全局down/restart。业务接入需在其开发工程中引用同版amr_msgs并持续发布正式速度Topic，调试容器不替代业务生产者。

本次Windows生成的离线包`SHA256SUMS`使用CRLF；Linux核对原包时使用`sed 's/\r$//' SHA256SUMS | sha256sum -c -`。不改动已冻结包；新部署清单已用LF生成并在RK逐项校验通过。

## 不使用容器时

仓库根目录运行`bash rk3576/build_interfaces.sh`，默认生成build/rk_sdk_0_4_0；在独立终端`source rk3576/env.sh`后运行`python3 tools/amr_debug_monitor.py --build-id <交付清单标识> --seconds 60 --out <新记录路径>`。缺ROS/配套SDK会明确退出。正式控制使用原生Topic，不另造调试运动协议。

## 烧录后接机顺序

1. 先确认现场和急停保持，再核对/烧录本交付HEX，启动现有Agent和新只读容器，保持急停至少60秒，验证版本/源年龄/四轴静止/BMS/灯及资源。
2. 现场确认可动后解除急停、按IN03完成本地确认。既有人工启动门控保留；其后由STM32先顶升下原点、再旋转扫描中心，RK不用发送HOME。回零期间外部运动帧全部丢弃。
3. 状态init_state=4、motion_allowed及有效位符合契约后，才安排低速正式命令、单通道停发/断联/安全恢复验证。故障后不能只重连续跑，需排故/IN03并完整回零。地面0.5m与对地朝向保持需要外部观测，架空编码器不能替代验收。

本轮已完成步骤1的急停保持只读范围；步骤2/3未执行。接口详见[规划](../ros_msgs/amr_msgs/接口规划.md)及[工作包](../docs/development/10-开发工作包与进度计划.md#velocity-topic-change)。

---

<details>
<summary>0.3.0历史交接说明（仅用于旧冻结包，不适用新版）</summary>

# AMR统一RK联调交接包

面向ROS 2 Humble主控算法联调。STM32负责实时控制、本地安全与轮式里程计；主控负责定位、导航、任务、TF和融合。地面里程计标定安排在移交后。

## 1. 交付内容与版本

交接目录包含：

- `firmware/`：本轮冻结HEX、BIN、ELF、MAP；以`manifest.json`与`SHA256SUMS`核对。
- `ros_ws/src/amr_msgs/`：与固件一致的0.3.0接口源码，6种msg和Lift/Rotate Action，不含旧DriveState。
- `scripts/`：接口构建、ROS环境、Agent启动、仅订阅的接机检查。
- `config/`：1200B DDS配置、冻结的联调构建配置和机械参数参考。
- `docs/`：字段、单位、方向、有效性、取消/结果语义与测试边界。
- `checks/`：交付前检查结果，接机阶段标记以`manifest.json`为准。

本包不携带RK的ARM64 ROS/Agent二进制；主控需已具备ROS 2 Humble、`colcon`、`rclpy`、`nav_msgs`、接口生成依赖及可运行的Humble micro-ROS Agent。电脑替代检查不等于RK硬件部署已验收。

### 本次交付验收（2026-10-20）

已将本包同一HEX烧录至STM32，并用开发电脑临时占用RK地址完成：60秒急停保持共存、五路状态与双Action发现、IN03放行、1秒组合速度及STOP、两轴HOME、顶升10→0mm、旋转90→0°、5秒保持。6个Action目标全部成功，现场确认正常。

最终急停已按下再完全释放，软件锁存保留、运动许可0，各轴静止。电脑Agent和临时网络均已撤销，可以接回RK；主控部署Agent并完成只读检查后，仍需本地IN03确认，再显式HOME。详细结果和首次STOP工具中止记录保留于`checks/`。

## 2. 网络与启动

| 设备 | 固定地址/端口 |
|---|---|
| STM32 | `192.168.58.100/24` |
| RK有线网口及Agent | `192.168.58.2/24`，UDP `8888` |
| BMS串口服务器 | `192.168.58.102:1001`，TCP |

STM32向`.2:8888`主动发起micro-ROS通信，源端口是动态端口。只启动一个Agent，不要让开发电脑和RK同时占用`.2`。本固件`ROS_DOMAIN_ID=0`，节点名`/amr_drive`，无命名空间。算法进程与Agent须使用同一ROS域和统一系统时间；命令使用真实ROS epoch，禁止`use_sim_time=true`且无有效时钟的客户端。

先在交接目录执行：

```bash
sha256sum -c SHA256SUMS
bash scripts/build_interfaces.sh
source scripts/env.sh
bash scripts/start_agent.sh
```

Agent若装在独立工作空间，先设置`AMR_AGENT_SETUP=/绝对路径/install/setup.bash`。脚本不会自动下载或安装Agent；缺失时会明确退出。也可使用团队已有的Humble Agent容器，以host网络运行`udp4 --port 8888`，保持ROS域及DDS配置一致。

另开终端执行`source scripts/env.sh`后运行算法或ROS工具。该脚本设置Fast DDS UDP限包长1200B；实际ROS进程必须继承此环境，仅启动Agent后修改另一个shell不会影响已运行进程。

如需systemd自启，将完整交接目录放在`/opt/amr-rk`，把`scripts/micro_ros_agent@.service`复制到`/etc/systemd/system/`。如Agent在其他工作空间，可在`/etc/amr/micro_ros_agent.env`设置`AMR_AGENT_SETUP`。之后按本机服务管理流程启用对应用户实例；首次接机建议前台运行确认后再自启。

## 3. 上电和恢复顺序

1. 停止算法命令发布，确认机构空间和车体状态适合联调。上电不自动移动或回零；四驱动器仍按已有流程启动使能。
2. 建立Agent连接，等待状态新鲜。急停/防撞有效、充电中、BMS不可用等原因必须先解除。2026-10-26待部署新版已取消本地SOC门槛，电量由上层决策，0%/5%的有效SOC本身不限制车轮或机构。
3. 本地IN03按下约1秒再松开，完成受控确认与自检。无需按MCU RESET，禁止用软件写锁存代替按键。
4. `SystemStatus.fsm_valid=true`且`fsm=3 READY`后可发送新的底盘指令；READY不表示机构已回零。
5. 分别向`/lift`和`/rotate`发送HOME，等待标准SUCCEEDED及homed/position_valid、停车/保持证据。然后才能定位。
6. 急停/防撞/BMS失联事件恢复后仍需IN03确认。非充电且其他原因消失才可放行；2026-10-26待部署新版不再要求SOC>5%。按键不会续跑旧目标，机构原点会失效，需重新HOME。

IN03为常开按钮、按下接输入GND，确认在松开边沿发生。现有输入出现过短暂松开，未宣称触点长按稳定性已验收。

## 4. 接口与单位

| 接口 | 类型 | 约定 |
|---|---|---|
| `/motion_cmd` | `amr_msgs/msg/MotionCommand` | 目标100Hz；非零递增seq、当前ROS stamp、有效期1～200ms。`linear_mm_s`前进为正，`angular_mrad_s`俯视逆时针为正 |
| `/light_cmd` | `amr_msgs/msg/LightCommand` | 业务灯光；无法覆盖本地安全灯效，按租期刷新 |
| `/wheel/odom` | 标准`nav_msgs/msg/Odometry` | 目标50Hz（运动/静止一致）；2026-10-26板上静止观测约49.3Hz、典型20ms，RK实收待确认；m/rad/m·s⁻¹/rad·s⁻¹，无效停发，不发TF |
| `/safety_state` | `amr_msgs/msg/SafetyState` | 20Hz；独立输入、输出、故障锁存及禁止方向字段；待部署新版的low_battery_latched兼容保留、恒false |
| `/mechanism_state` | `amr_msgs/msg/MechanismState` | 10Hz；顶升mm、旋转连续累计mrad；每轴独立有效性/原点 |
| `/battery_state` | `amr_msgs/msg/BatteryState` | 5Hz；mV、mA（正放电）、SOC千分比、温度0.001℃及年龄 |
| `/system_status` | `amr_msgs/msg/SystemStatus` | 10Hz；FSM、链路、速度/里程计有效性、命令回执、资源、灯带 |
| `/lift` | `amr_msgs/action/Lift` | HOME=0/POSITION=1；0～72mm，速度上限10000µm/s；下端0、上端72mm校准 |
| `/rotate` | `amr_msgs/action/Rotate` | 中心HOME；非零目标毫度的符号选方向，0°最短路径；±359°，上限100000mdeg/s |

状态Topic及两个命令Topic使用Best Effort/Volatile。Action是标准ROS Action：不要将SendGoal accepted当成已完成，Cancel受理后须等最终停车结果；详见`docs/Lift.md`与`docs/Rotate.md`。没有远程急停清除或参数写入Service。

**首版联调底盘限幅为±100mm/s、±200mrad/s，允许同时非零。** 超出值由底盘控制层限幅，命令受理不代表按原数值执行。Nav2等标准`cmd_vel`不会自动接入本固件，主控需按接口封装：m/s×1000→mm/s、rad/s×1000→mrad/s，逐帧更新序号、时间戳和TTL。STOP用mode=0、enable=false、两速度0。不要无限重复同一stamp或把失效上游指令当成新命令持续刷新。

Action准入有效期为1～1000ms；执行期限单独设置，HOME建议120000ms。首次HOME用顶升1000µm/s、旋转5000mdeg/s；定位档默认顶升10000µm/s、旋转先30000mdeg/s。HOME是显式动作，请先确认空间。

当前180°时，目标+270°表示逆时针90°，目标−90°表示顺时针270°；两者终点相同。旋转Action结果是0～359.999°朝向，MechanismState的mrad则为连续坐标，不能混用单位或归一化规则。

## 5. 只读接机检查

在独立终端：

```bash
source scripts/env.sh
# 硬件急停按住、没有发布者驱动任何轴时
python3 scripts/smoke_check.py --phase estop --out checks/site-estop.json
# 按现场流程释放急停并用IN03确认后，各轴静止时
python3 scripts/smoke_check.py --phase ready --out checks/site-ready.json
```

脚本只订阅5个状态Topic并检查两个Action能否发现，不发布命令、不发送Goal或清锁存。要求各轴静止，输出文件必须为新文件；失败查看JSON中error和最后状态。

常见情况：只有Topic名字没有新数据时先核对`.2`、UDP8888、ROS域与DDS环境；FAULT看安全锁存；充电中先断充；IDLE通常仍需本地确认；SELFTEST核对Agent/时间/驱动；机构POSITION拒绝先检查原点。详细阻塞原因和IN03拒绝原因当前未通过独立Service公开，可联系固件侧读取诊断。

## 6. 里程计和后续范围

`frame_id=odom`，`child_frame_id=base_link`；参考点为两驱动轮中点。当前轮半径100mm、轮距785mm、驱动轴到轮比227/100；沿用现有参数，移交后再做地面标定。协方差是先验，未测定实际地面噪声。算法同事负责TF和融合；若base_link位置不同，需要正确的参考点转换，不能只改frame名称。

本轮交接前只做空载架空精简接机；不重复全部速度档，不做地面标定。负载、并发、高速地面行为、长稳、完整故障矩阵、跨掉电故障记录和诊断/参数Service仍属后续。活动Goal中断后IN03恢复的新增板测已按用户决定取消，不冒记通过。

</details>
