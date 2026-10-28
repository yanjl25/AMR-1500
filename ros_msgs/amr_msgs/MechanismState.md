# 机构速度命令与状态（0.4.1）

定义：[MechanismCommand.msg](msg/MechanismCommand.msg)、[MechanismState.msg](msg/MechanismState.msg)。本版本不生成Lift/Rotate Action。旧版同名状态布局不兼容，必须配套SDK；只读工具先在新诊断Topic核对400/build_id，再订阅本状态。

命令每帧包含两轴完整目标：lift_velocity单位m/s，上升为正；rotate_velocity单位rad/s，相对车体、俯视逆时针为正。零速停止相应轴；两值需有限，一值非法清双轴缓存。约10Hz刷新，连续300ms未收到有效帧主动零速。2026-10-26起RK配置上限为顶升0.02m/s、旋转180°/s（π rad/s），底盘线速度2m/s、角速度0.5rad/s；这些是配置上限，新的高速档尚未实测。统一修改入口为`firmware/cmake/rk-velocity-topics.cmake`。

反馈四物理量：lift_velocity m/s、rotate_velocity rad/s、lift_height m、rotate_angle rad。速度来自驱动反馈，顶升按实测非线性高度表修正；高度相对下原点，实测工作行程72mm。角度相对本次中心零点连续累计，经过360°/零位传感器不归零。

每个物理量有独立valid位；位置还要求referenced为真。急停/安全故障会撤销位置参考，消息填充时把无效高度/角度置0，这不表示机构真实回到零点；主控应显示“位置无效”，不能把0当作当前位置用于动作判断。此版本不改变既有安全恢复与重新回零要求。

lift_sample_age_ms/rotate_sample_age_ms保留原始反馈样本年龄；无可用样本为UINT32_MAX，重复发布不会刷新源年龄。机构反馈新鲜度阈值为100ms。0.4.1删除lift_stamp、rotate_stamp、time_synced；主控本机记录接收时刻并检查接收超时，样本年龄只反映STM32生成消息时的数据年龄，不包括随后网络传输或排队延迟，不能替代接收超时，也不再提供跨传感器精确时间对齐。标准/wheel/odom仍保留Header时间戳及原有同步门控。uptime_ms为32位毫秒计数。

init_state：0初始化、1等待、2顶升HOME、3旋转HOME、4就绪、5故障。init_reason：0无、1启动许可、2顶升HOME失败、3旋转HOME失败、4安全禁止、5旧BMS禁止（兼容保留，不再产生）、6反馈、7输出、8等待本地恢复。motion_allowed仅作观测，不能替代STM32本地准入。

传感器使用独立布尔字段：lift_upper_active、lift_lower_active、rotate_zero_active，以及各自的lift_upper_valid、lift_lower_valid、rotate_zero_valid。valid=false时，active=false不能解释为未触发；三路来自同一安全输入快照，目前有效性一起更新。旋转零位用于参考，不限制普通旋转方向。

驱动状态有效性也改为lift_drive_status_valid、rotate_drive_status_valid。对应有效标志为true时，fault_code 0表示无当前驱动故障、0xffff表示设备FAULT、0xfffe表示状态字故障位置1；无效时0不能解释为无故障。初始化/回零失败另看init_reason。

回零由STM32本地执行，RK不发回零/定位请求。HOME/故障阶段不缓存外部速度；普通停发恢复要求新有效帧，故障后要经IN03确认和完整顺序HOME。完整约束见[固件接口契约](../../docs/development/04-接口契约设计.md#velocity-topic-v4)。


0.4.1 / interface_version=401为不兼容布局更新：删去三项轴时间字段及位掩码/位常量，替换为具名布尔字段。RK SDK、STM32静态库及固件需配套重建；旧0.4.0不能混用。
