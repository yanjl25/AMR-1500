> 历史0.3.0接口：0.4.0不生成此消息/Action，也不创建对应运动入口；仅用于旧冻结产物回溯。

# Rotate Action v1（amr_msgs 0.3.0）

接口：`/rotate`，RK3576 → STM32。正式ROS Action：SendGoal/GetResult/CancelGoal服务、Feedback和GoalStatusArray话题。每轴一个活动目标，使用标准Cancel，不新增方向字段或急停清除入口。

## 目标

| 字段 | 单位与约定 |
| --- | --- |
| operation | HOME=0：重新扫描磁检测区中心并回零；POSITION=1：已有原点下定位 |
| action_id | 非零递增业务编号；UUID独立，重复UUID内容必须完全一致 |
| stamp、valid_for_ms | 同步ROS时间，准入有效期1～1000ms；拒绝未来、过期和旧连接请求 |
| target_angle_mdeg | ±359000，毫度；POSITION非零数值兼带目标朝向和方向；HOME必须为0 |
| max_speed_mdeg_s | 1～100000，毫度/秒；100000=100°/s；HOME另受低速扫描上限约束 |
| execution_timeout_ms | 1000～120000ms；按搜索/路径及加减速留足时间，超时本地停车 |

目标是相对传感器中心零点的绝对角度，不是相对当前位置的转角。非零正值指定逆时针，负值指定顺时针。朝向按目标模360°计算，路程按指定方向计算：当前180°时，+270°逆时针转90°，−90°顺时针转270°，两者终点均为270°。

POSITION的0°走最短路径，恰好180°等距时固定逆时针；在±3°到位容差内直接停车完成，不隐含整圈。普通定位到0不重新校零，重新校准使用HOME。目标范围是±359°，并非机构只能旋转这一圈，内部使用连续编码器坐标。

## 上电与回零

每次MCU启动清除原点有效性。当前RK联调配置明确`AMR_ROTATE_AUTO_HOME=OFF`：Agent连接或IN03确认均不自动启动旋转，由主控发送标准HOME并等待成功、homed及position_valid后再定位。历史自动HOME配置仅在独立开关启用时生效，不能把Agent重连等同上电。驱动/反馈、安全、BMS非充电及停车保持条件仍必须满足。

检测区外起步：逆时针完整扫描进入和退出边沿。检测区内起步：先顺时针退出并留少量间距，停稳后逆时针完整扫描。记录同方向的两个边沿对应的连续编码器位置，取中点并返回；停车保持后才置homed。正常定位经过IN02不停车、不在触发边沿清零。

启动HOME被急停、失联、反馈异常等中断后，不自动重试或清锁存。HOME搜索不到标记、常有效、编码器无进展、反向、超速、窗口不合理等均失败停车。只读配置AMR_ROTATE_MOTION_ENABLED=OFF，启动HOME和外部动作均禁用。

## 反馈与结果

- angle_mdeg / final_angle_mdeg：相对零点的朝向，归一化到0～小于360000mdeg，必须同时检查position_valid/homed。
- target_angle_mdeg：原始带符号命令；error_mdeg：沿本次已选择的连续编码器目标计算的剩余有符号角度，不用两个归一化角度直接相减。
- MechanismState.rotate_position_mrad：保留逆时针为正的连续累计角坐标，单位mrad；它和Action结果的归一化毫度表达不同。
- phase沿用机构枚举：0未回零、1空闲、2初始退出、3寻找进入边沿、4返回窗口中心、5扫描退出边沿、6定位、7停车确认、8故障；按字段枚举解释，不按数值顺序推断先后。
- outcome：1受理、2成功、3取消、4失败；ROS外层状态使用标准SUCCEEDED/CANCELED/ABORTED。Cancel受理不表示已经停转，须等结果与停车证据。
- stopped_confirmed要求新鲜的驱动目标回读为0、实际原始速度为0；holding_verified是使能状态下的编码器稳定观察，不证明机械抱闸闭合、带载或断电保持。
- 故障reason沿用mechanism_action.h；准入拒绝分类100～107见rotate_action_link.h。结果缓存8项、保留60秒，不动态扩容。

## 当前验证范围

中心HOME、30/70°/s常用定位、标准Cancel、运动急停、失联重连及100°/s空载代表定位已验证；编码器终点误差不替代外部机械量角。RK联调保留100°/s配置上限，初接机按低速、空载、顺序动作检查；负载及并发属于后续范围。
