# /safety_state：STM32以5Hz发布，接口版本0.4.1；只读监控摘要。
# 与0.4.0位掩码布局不兼容，RK接口包及STM32静态库必须配套重建。
uint32 uptime_ms                    # 本次启动后的运行时间，ms；约49.7天回绕。
bool data_valid                    # 安全输入/输出快照已采样、读取成功且年龄<100ms。
# data_valid=false时，其余字段不能用于当前安全判断；true也不等于允许运动。

# 当前逻辑输入：已去抖并按有效极性归一化，true表示检测到/按钮按下。
bool lift_upper_active                # IN00：顶升上限位。
bool lift_lower_active                # IN01：顶升下限位。
bool rotate_zero_active               # IN02：旋转零位磁铁。
bool reset_button_pressed             # IN03：本地人工复位按钮。
bool bumper_front_active              # IN10：前防撞。
bool bumper_rear_active               # IN11：后防撞。
bool input_in12_active                # IN12：预留输入。
bool estop_pressed                    # IN13：当前急停反馈。

# MCU输出锁存寄存器回读：true为高电平/输出使能，不证明继电器或负载已动作。
bool output_out00_enabled             # OUT00：BMS保持回路输出。
bool output_out01_enabled             # OUT01输出。
bool output_out02_enabled             # OUT02输出。
bool output_out03_enabled             # OUT03输出。
bool output_out04_enabled             # OUT04输出。
bool output_out05_enabled             # OUT05输出。
bool output_out06_enabled             # OUT06输出。
bool output_out07_enabled             # OUT07：KA1充电允许输出。

# 事件锁存：输入/通信/SOC恢复后仍保持，需本地IN03确认恢复。
bool estop_latched                    # 急停事件锁存。
bool bumper_front_latched             # 前防撞事件锁存。
bool bumper_rear_latched              # 后防撞事件锁存。
bool bms_offline_latched              # 兼容旧字段名：当前BMS失联，自动恢复；不锁存、不限制动作。
bool low_battery_latched              # 兼容保留，当前恒false；SOC运动策略由上层决策。

# 当前安全禁止方向：true表示禁止；false不代表启动/回零等全部准入条件已满足。
bool chassis_forward_blocked          # 禁止底盘前进。
bool chassis_reverse_blocked          # 禁止底盘后退。
bool chassis_cw_blocked               # 禁止底盘俯视顺时针转向。
bool chassis_ccw_blocked              # 禁止底盘俯视逆时针转向。
bool lift_up_blocked                  # 禁止顶升上升。
bool lift_down_blocked                # 禁止顶升下降。
bool rotate_cw_blocked                # 禁止机构俯视顺时针旋转。
bool rotate_ccw_blocked               # 禁止机构俯视逆时针旋转。
