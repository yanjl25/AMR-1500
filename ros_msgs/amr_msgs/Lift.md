> 历史0.3.0接口：0.4.0不生成此消息/Action，也不创建对应运动入口；仅用于旧冻结产物回溯。

# Lift Action v1

接口`/lift`，STM32服务端，算法端负责业务客户端。HOME、定位、Cancel、实际高度映射、10mm/s端点三往返及运动急停/失联均有空载板测证据。2026-10-20 RK联调配置将已验证的72mm行程、10mm/s上限、端点参考及10mm保护带固定到`config/lift_vehicle_config.h`；默认未选配置仍禁动。联调版不自动HOME，启动或IN03恢复后由主控明确发送HOME并检查结果，未回零拒绝POSITION。消息字段未变。

## Goal

|字段|单位/约束|语义|
|---|---|---|
|operation|0 HOME、1 POSITION|回零或定位；取消走标准CancelGoal|
|action_id|非零uint32|当前连接内递增，允许回绕但新旧差须小于2³¹；业务ID与内部内核ID分开|
|stamp|ROS绝对时间|客户端发送时刻；必须不早于当前Agent连接同步完成时刻，也不能晚于服务端当前时间|
|valid_for_ms|1～1000 ms|首次准入时效；不是动作运行TTL，不周期刷新|
|target_height_mm|0～72 mm|本次下原点的绝对高度；HOME必须0，未回零拒绝POSITION|
|max_speed_um_s|1～10000 µm/s|本地速度/回零参数仍限幅；支持细搜索亚毫米速度|
|execution_timeout_ms|1000～120000 ms|完整动作期限，与准入有效期和各段搜索/停车期限分开|

### 2026-10-16 限位参考配置

显式开启`AMR_LIFT_LIMIT_REFERENCE_BENCH`的独立空载固件中，POSITION目标0/72mm表示下/上端动作，必须由对应可信限位触发、停车确认及保持证明后才SUCCEEDED。到预计高度但限位未到不会提前完成，而是按减速及低速接近继续寻端；允许估算高度保护带−10～82mm，带外停车失败。目标本身仍只接受0～72mm。

首次仍通过HOME建立可信下端参考。下端停稳校准0mm，上端停稳校准72mm；后续使用原分段非线性映射，按可信端点调整编码器零点和跨度。校准时更新控制与发布参考，速度由原始编码器速度计算，不对校准后的高度跳变差分。限位触发立即停止该方向，校准提交等待停车/保持，不会为了测试机械止挡而继续下压已触发的限位。

普通中间目标碰到预期方向的端点时，仅在触发位置及目标距该端均符合已配置容差时正常停稳、校准并完成；目标与端点相差超过±10mm、错位限位、双限位、超速/反馈失效等仍按异常停止。安全、Cancel或失联优先，重连不会自动恢复旧动作。取消正常运动保留原有参考策略，安全/反馈/失联等故障使参考失效。

运动无进展使用原始编码器坐标：启动宽限750ms，实际输出方向非零后，连续1秒未累积至少50µm的名义编码器坐标进展（约620count）即零输出并报告reason12。来源仍刷新或速度反馈非零不能替代编码器进展。这只说明运动无进展，可能是堵转、传动止挡或编码器问题，不直接诊断为编码器损坏。HOME仍保留低速、多段及独立行程/超时保护。

客户端需与Agent使用共同时间基准；v1不接受未来时间戳，没有未来余量。时间同步未完成禁止受理。这个规则不是密码学鉴权或持久化启动nonce；内部boot_generation=1仅供本次启动上下文匹配。

同UUID且所有目标字段相同：返回原受理时间，不重启/续期，可读取缓存终态。同UUID字段冲突拒绝；不同UUID的旧业务ID也拒绝，不改变已授权的活动动作。新普通目标在已有活动目标时BUSY。

服务可发现不代表允许运动。参数、当前反馈、保持证据、安全输入、BMS和原点均按本地规则检查。Goal accepted只代表进入机构交接，最终动作内核受理失败会ABORTED；不能把accepted当成电机已执行或机械到位。

## Feedback / Result

反馈10 Hz：uptime_ms、业务action_id、phase、homed、position_valid、height_um、target_height_um、error_um、faults、stopped_confirmed、holding_verified。高度/误差仅在position_valid时具有绝对高度意义；回零前不假设零点。

阶段：0未回零、1空闲、2退出初始原点开关、3粗搜索、4退离、5细搜索、6定位运动、7停车确认、8故障。实际速度/限位等基础只读状态仍在MechanismState。

结果包含业务action_id、outcome、reason、homed、position_valid、最终height_um及停车/保持证据。outcome：2 SUCCEEDED、3 CANCELED、4 FAILED。标准GetResult.status使用ROS值4成功、5取消、6终止；UNKNOWN为0，不能把未知/容量不足结果当成动作终态。

Cancel接受后先进入CANCELING，确认停车及保持后才CANCELED。取消与待执行目标同拍处理时，机构任务先处理请求再处理取消，生成输出前已是零意图。停止超时可ABORTED并明确未确认停车，同时STM32继续停止处理；不得报告SUCCEEDED/CANCELED。

|reason|含义|
|---|---|
|0～11|0无；1配置；2反馈；3安全；4限位；5搜索行程/期限；6执行超时；7停车超时；8回零重复性；9范围；10设备；11时间/代次|
|12～14|12原始编码器运动无进展；13运动反向；14反馈超速。reason12不等同于已确认堵转或编码器损坏|
|100～107|100协议；101BUSY/查询容量；102旧会话/旧ID；103准入过期/未来时间；104未就绪；105机构交接受理失败；106保留的断线原因；107未知结果|

标准SendGoal响应仅含accepted和受理时间，不附自定义拒绝原因。STM32内部诊断保留拒绝计数及最后原因，当前不新增业务诊断Topic。

## 标准实体及容量

|类别|名称|QoS/行为|
|---|---|---|
|Service|`/lift/_action/send_goal`|可靠，深度4|
|Service|`/lift/_action/get_result`|可靠，深度4；运行中延迟回复|
|Service|`/lift/_action/cancel_goal`|标准action_msgs/CancelGoal，可靠，深度4|
|Topic|`/lift/_action/feedback`|可靠，深度1，10Hz|
|Topic|`/lift/_action/status`|标准GoalStatusArray，可靠、Transient Local、深度1，5Hz|

一个活动目标，8个固定目标记录；终态在当前连接内保留60秒，缓存满拒绝新目标，绝不覆盖活动目标。最多8个挂起GetResult请求，相同请求头不重复占位；超过容量返回UNKNOWN并标注BUSY，客户端可重试查询，不能据此判断机械失败或停车。

Cancel支持指定UUID、全部、接受时间截止条件；仅一个活动目标，所以goals_canceling固定容量1。未知UUID返回ERROR_UNKNOWN_GOAL_ID，已终态返回ERROR_GOAL_TERMINATED；重复取消不新建内核请求。

Agent断线清未执行请求、停止旧动作并撤销可信原点；重连不恢复，旧会话结果缓存清空。连接丢失时无法保证把结果送达客户端。内部动作ID跨Agent重连接续分配，避免与旧内核请求碰撞；MCU重启重新开始。

实现使用标准ROS Action的3个Service和2个Topic，通过原生rcl管理固定缓存和延迟结果；未依赖rclc Action服务器自动回收目标的策略。可由标准rclpy.ActionClient调用，已用实际C接口源文件和模拟机构完成独立进程Humble测试。
