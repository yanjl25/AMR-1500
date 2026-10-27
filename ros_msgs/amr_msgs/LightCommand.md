# LightCommand 接口约定（v0.2）

`LightCommand` 是 RK3576 下发给 STM32 的灯光场景指令。主控按工作状态（`kFault`/`kCharging`/`kNormalRunning`/`kLeft`/`kRight`/`kBack` 等）查 `light_sound.json` 配置，算好 4 灯位的 RGB/模式/频率后下发；STM32 只负责渲染，不做状态名到灯光的映射。这是"只关心最新值"的连续设定，用 Best Effort / Volatile，低频（状态切换或 1 Hz 保持）发布即可。

## 字段与校验规则

| 字段 | 约定 |
| --- | --- |
| `seq` | 非零；同一在线 Agent 会话内按 `uint32` 模数递增。从 1 开始，`UINT32_MAX` 后回到 1。重复或乱序值会被拒绝（与 `MotionCommand` 同规则）。 |
| `operation` | 0=`SET`：设置并刷新指定层；1=`CLEAR`：释放指定层。其他值整条拒绝。CLEAR 忽略 rgb/mode/freq_hz/valid_for_ms，但仍验证 seq 和 prio。 |
| `valid_for_ms` | SET 必填，100～10000 ms；从 STM32 接受命令计时。推荐 3000 ms，并以 1 Hz 刷新。零值不表示永久有效。 |
| `rgb` | 固定 12 个 `uint8`，目标颜色强度 0~255；依次为左前 R/G/B、右前 R/G/B、左后 R/G/B、右后 R/G/B。灯位顺序与 `system_status.light_target_rgb` 完全一致。 |
| `mode` | 固定 4 个 `uint8`，灯位顺序相同：0 常亮、1 熄灭、2 呼吸、3 闪烁。**与手册 `model` 编码完全一致**，主控直接透传 JSON 值、不做转换；其他值无效。 |
| `freq_hz` | 固定 4 个 `uint8`，灯效频率 Hz；呼吸/闪烁必须为 1～10，超出整条拒绝。常亮/熄灭忽略频率并归一为 0。此校验在命令接入层完成。 |
| `prio` | 0=`NORMAL`、1=`CHARGING`；`>=2` 会被拒绝。SAFETY 优先级由 STM32 本地急停逻辑独占，主控不能下发（本地安全闭环）。 |

SET 的 seq 为 0、prio >= 2、operation/mode 含未知值、TTL 越界或动态灯效频率非法时，STM32 拒绝整条命令，不部分生效、不消耗序号、不延长旧场景有效期。接受/拒绝累计值在命令接入状态内保留，目前未加入上行 Topic。

## 优先级语义

STM32 内部按 `NORMAL < CHARGING < SAFETY` 分层，取最高有效层渲染：

- 主控 SET 的 `prio=0/1` 分别写入 NORMAL/CHARGING 层，更新场景和该层有效期；两层独立计龄，高层覆盖不会暂停低层有效期。
- **SAFETY 层由 STM32 本地急停/故障逻辑写入**，主控无法通过本消息设置或清除。
- 退出充电显示时，主控显式 CLEAR `prio=1`，再显示仍有效的普通层；仅发送 `prio=0` 不会释放充电层。高层全灭场景也仍是高层覆盖，不能替代 CLEAR。
- DmxTask 每 20 ms 检查有效期；到期层被永久标为无效，直到新的 SET。渲染高层时也检查并清理隐藏的低层，避免结束覆盖后恢复过期场景。
- Agent 会话退出/重建时，原子清除两种主控层并重置灯光序号；本地 SAFETY 层保留。主控必须重新发布，允许新会话从 seq=1 开始。

## 与上行遥测的关系

`system_status` 的 `light_target_rgb`/`light_mode`/`light_freq_hz` 回传的是 STM32 **实际渲染的目标场景**（含 SAFETY 本地覆盖后的结果），不一定等于最近一次 `LightCommand`。主控可用它做显示一致性核对；但 DMX512 单向输出，灯带无硬件回传，回传不能证明灯带实际发光（见 `SystemStatus.md`）。

## 可靠性与 QoS

使用 Best Effort / Volatile，由一个主控发布者负责两种业务层和全局序号。状态切换时立即发 SET，并周期刷新；CLEAR 丢包可用递增序号重发，且对应层最终会因 TTL 到期退出。每次刷新使用新 seq，重复/乱序命令不能续期。

TTL 从本机接受命令开始，不是主控生成时间；当前没有源时间戳，不能用此接口保证网络延迟上界。即使 Agent 会话仍在线，只要主控灯光发布停止，对应层也会过期。检测到 Agent 断联会清除业务层，检测前依靠 TTL；两种主控层均无效时，已有驱动渲染全灭，本地安全场景仍有最高优先级。

需要主动全灭时，SET 四灯位 `mode=1`（熄灭），该层仍需 TTL 和刷新。CLEAR 的意义是释放优先级，回退到其他有效层；没有其他层时才全灭。安全层清除仍由本地安全逻辑负责，灯光命令不复位急停锁存。

## 主控使用示例

| 场景 | 操作 |
| --- | --- |
| 普通运行 | SET，prio=0，valid_for_ms=3000，每秒刷新、新seq。 |
| 开始充电 | SET，prio=1，valid_for_ms=3000，每秒刷新；普通层按需要继续刷新。 |
| 结束充电 | 更新普通层，再 CLEAR prio=1；CLEAR 使用新的全局seq。 |
| 暂时灭灯 | SET 对应层，四个mode均为1，继续刷新。 |
| 断联恢复 | 新Agent会话序号可从1开始，两种业务场景须重新下发。 |

## 构建与静态资源

灯光订阅由 `AMR_ENABLE_LIGHT_CMD` 控制，默认 OFF。启用前重编 Humble 静态库和 PC/RK3576 的 amr_msgs；消息包含固定数组，没有动态字符串。配置现在预留 5 发布者、2 订阅者、7 Topic，executor 最多 2 个订阅句柄，仍是 1 节点、1 会话。灯光订阅创建失败时不能进入正常会话循环，避免漏接灯光命令仍报告 Agent 在线。

## 2026-10-10 验证与交接

- 灯带独立套件（遥测、命令与现有 DMX 组帧）428 项检查全部通过；BMS 623 项检查与分层检查通过，未运行运动控制测试。
- 覆盖显式释放、隐藏层过期、续期/重复/乱序、非法末灯位整条拒绝、TTL/频率边界、断联会话清场与序号重置、安全层保留、时间/序号回绕，以及渲染 tick 时间早于并发新命令时不误判过期。
- Humble 静态库已重新生成，生成头文件确认订阅池为 2、Topic 池为 7，LightCommand 包含 operation/valid_for_ms。PC/RK3576 的 amr_msgs 仍需按本版本重编。
- `build/target_light` 同时启用 micro-ROS、BMS 和灯光订阅，构建成功：Flash 217516 B、SRAM 81976 B、CCM 45072 B；灯光/BMS关闭且micro-ROS开启的配置也构建成功。
- ARM无优化构建：light_callback 栈帧56 B、micro-ROS任务函数352 B、task_tick 128 B；仅为单函数栈帧，运行时高水位、空闲堆与实际Agent重连仍待上板。
- 没有烧录或发送硬件命令。灯带启动时不再reset全部层，避免擦掉安全任务已提交的场景；业务超时检查仍由原20 ms渲染任务执行。

固件目录中的独立构建命令：

```powershell
cmake -S . -B build/target_light -G Ninja -DAMR_TARGET=target "-DCMAKE_TOOLCHAIN_FILE=$PWD/cmake/arm-none-eabi.cmake" -DAMR_ENABLE_MICROROS=ON -DAMR_ENABLE_BMS_TCP=ON -DAMR_ENABLE_LIGHT_CMD=ON
cmake --build build/target_light
```

板级验收按顺序检查：普通SET与1Hz续期 → 充电覆盖 → CLEAR充电回退 → 停发超过TTL全灭 → 本地安全覆盖且不被主控清除 → Agent断联/重建后旧场景不恢复、seq从1重新接受。检查system_status中的仲裁结果与本地发送诊断；DMX灯带实际发光仍需现场确认。
