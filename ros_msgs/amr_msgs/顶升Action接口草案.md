# 顶升Action接口草案（待字段签认）

更新（2026-10-14）：用户已同意单一`/lift`及目标字段作为可联调v1，现已生成`action/Lift.action`并实现STM32服务端。正式契约见`Lift.md`；以下为此前评审草案，状态描述不再代表当前实施状态。当前仍禁动、未做真实机构Action验收。

建议单一`/lift` Action，目标操作HOME/POSITION；取消使用ROS Action标准请求，本地STOP及安全否决优先。本文是评审稿，不创建占位.action或宣称接口已接入。

| 建议目标字段 | 语义 |
|---|---|
| operation | HOME/POSITION，其他拒绝 |
| action_id | 非0业务请求ID；Action UUID继续用于目标/取消关联 |
| stamp、valid_for_ms | 首次接收时效，与执行期限分离 |
| target_height_mm | POSITION为本次下原点的绝对0～72mm；HOME要求填0 |
| max_speed_um_s | 正数且≤10000µm/s，支持亚毫米/s、本地参数继续限幅 |
| execution_timeout_ms | 完整动作期限，受回绕和各段超时限制 |

boot/session标识、时间同步、重复终态查询/结果保留需与算法端签认；不能用每次启动恒为1的假代次声称防重放。现内核boot_generation是适配器输入，尚无生产适配。

反馈建议：uptime、action_id、阶段、homed/position_valid、实际height_um、目标/误差、故障和停止确认。MechanismState继续提供只读状态，真实回零/位置生产端接通后才置有效。

结果：SUCCEEDED/CANCELED/FAILED、固定原因枚举、真实最终高度及有效性。接受目标、提交驱动目标、机械到位分别表达；取消接受后等停止保持确认才CANCELED。停止超时或保持证据缺失不能成功。

单轴一个活动目标，新运动请求BUSY，重复不重启/续期；失联/急停/故障停止，原点失效后必须重新回零，不续跑旧动作。

实施需要：固定目标容量及micro-ROS实体/executor/栈重新核算；当前Service容量1不够目标/结果/取消服务。生成库和PC/RK的amr_msgs配套更新，先做禁动作联调。本方负责STM32服务端执行及反馈，算法同事负责高层业务客户端。
