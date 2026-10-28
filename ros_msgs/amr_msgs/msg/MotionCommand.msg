# 同一个在线 Agent 会话内按 uint32 模数递增，0 无效。发送端从 1 开始，
# UINT32_MAX 后回到 1。STM32 在 Agent 断连/重连后重置序号基准。
uint32 seq
# 发送端生成命令时的 ROS Epoch 时间。当前固件要求 Agent 时间已同步，
# 拒绝超前超过 20 ms 的时间戳；命令年龄达到 valid_for_ms 后拒绝。
# 剩余有效期换算为本地单调时钟截止时间，最终停车保护由 STM32 本地实现。
builtin_interfaces/Time stamp
# 从 stamp 起的命令有效期：1..200 ms。重发旧命令不能更新其 stamp。
uint32 valid_for_ms
# 车体物理速度：线速度正值前进、负值后退；角速度正值表示逆时针。
int32 linear_mm_s
int32 angular_mrad_s
# 0 STOP：速度必须为零且 enable=false。
# 1 VELOCITY：enable=false 时速度必须为零，表示请求撤销驱动使能；
# enable=true 且速度为零表示保持使能静止。未知值会被拒绝。
# 急停由本地安全逻辑处理，不能通过此消息请求或清除。
uint8 mode
bool enable
