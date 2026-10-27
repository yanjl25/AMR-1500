# 系统状态与只读诊断（0.4.1）

定义：[SystemStatus.msg](msg/SystemStatus.msg)、[FirmwareDiagnostics.msg](msg/FirmwareDiagnostics.msg)。SystemStatus布局已经变化，不能与0.3.0 SDK混用。

/system_status 10Hz：保留uptime_ms、FSM及fsm_valid、agent_online、health_valid、reset_cause_bits，以及灯场景有效性/源年龄/发送结果/RGB/模式/频率。FSM新鲜度来自启动监督，Agent在线不代表RK仍发控制命令。旧业务seq回执及重复轮式量已经移除；位姿/速度读标准/wheel/odom，无效时该Topic停发。

/firmware_diagnostics 1Hz：interface_version=401，build_id为构建清单的32位源码/配置标识，不能代替ELF SHA256。包括启动阻塞/许可与本地复位计数；两通道接收/拒绝/限幅/源年龄/超时；四电机状态字、60FF实际回读、606C实际反馈及各自有效位/源年龄；CAN、以太网DMA、看门狗、堆、应用任务表栈最低余量、灯发送计数。

数组顺序固定：通道0底盘/1机构；电机0左轮node1、1右轮node2、2举升node3、3旋转node4。原始速度不换算为SI，60FF是驱动回读，不能填拟发送目标。年龄单位ms，没有样本UINT32_MAX；有效位清0时保留的原始数值不能当作当前事实。栈余量单位字节，测量范围为应用任务表，不覆盖lwIP/ETH/idle内部任务；minimum_stack_task为task_table中的任务编号。

command_last_reject：0无、1非有限、2未支持分量、3不可表示、4未就绪、5安全、6离线、7回零占用、8人工恢复。非法清对应通道且不续期；有限超限值受理并单独计限幅。诊断是只读快照，不写设备、不清锁存，也不发布任何运动命令。1Hz状态不能证明精确300ms停车或机械停稳时刻。

消费者先只订阅/firmware_diagnostics，核对401与指定build_id及运行时间推进，再订阅/mechanism_state和/system_status；版本不匹配或诊断超过3秒未推进时停止按新版状态解码。工具见[amr_debug_monitor.py](../../tools/amr_debug_monitor.py)。完整契约见[接口设计](../../docs/development/04-接口契约设计.md#velocity-topic-v4)。


实测来源补充（2026-10-21）：当前`motor_feedback_raw/age/valid`取原始TPDO缓存；静止车轮TPDO可能陈旧，有效位清0时不得把缓存0作为当前速度。轮式控制快照/里程计在TPDO陈旧时使用100ms内的SDO606C/6063，`/wheel/odom`仅在位置和速度有效且采样推进时发布；举升/旋转仍使用新鲜TPDO。`motor_target_raw`为真实60FF回读，但车轮正常轮询约4×500ms，不能要求其诊断100ms有效位始终置1。诊断尚不直接暴露车轮SDO原始采样来源，消费者必须保留有效性和来源区别；不改变消息布局或有效阈值。

0.4.1：SystemStatus消息布局保持；MechanismState/SafetyState布局变化，整个SDK版本统一为0.4.1，诊断interface_version改为401。
