# /system_status：STM32以5Hz发布的系统与灯光状态，接口版本0.4.1。
# 与0.3.0同名消息布局不兼容，主控和固件须使用配套接口包。
# 轮式位姿/速度见标准/wheel/odom；详细诊断见/firmware_diagnostics。

uint32 uptime_ms                    # STM32本次启动后的运行时间，ms；约49.7天回绕。
# 整车状态机：0上电初始化、1自检、2待机、3就绪、4运行、5充电、6受控停车、7故障锁存。
# 此枚举与MechanismState.init_state的机构初始化枚举不同。
uint8 fsm
bool fsm_valid                     # 整车状态及启动监督快照是否有效、新鲜；false时不要解释fsm。
bool agent_online                  # micro-ROS Agent会话在线；不表示主控仍在刷新运动命令。
bool health_valid                  # 系统健康诊断信息有效标志；true不等于无故障或允许运动。
# 本次启动的MCU复位原因位图，可同时有多个位置1：
# bit0上电、bit1NRST引脚、bit2欠压、bit3软件、bit4独立看门狗、bit5窗口看门狗、bit6低功耗。
uint32 reset_cause_bits

bool light_state_valid             # 灯光目标场景快照是否有效、新鲜。
uint32 light_state_age_ms           # 灯光场景快照年龄，ms；结合light_state_valid使用。
bool light_last_send_ok             # 最近一次灯光发送是否成功；不能证明灯带实际发光。
# 当前实际渲染的目标场景，包含急停等本地安全覆盖，不一定等于主控最近一次灯光命令。
# 灯位顺序固定：左前、右前、左后、右后；DMX为单向输出，无灯带硬件回读。
uint8[12] light_target_rgb          # 每灯R/G/B各0～255，顺序为左前RGB、右前RGB、左后RGB、右后RGB。
uint8[4] light_mode                # 每灯模式：0常亮、1熄灭、2呼吸、3闪烁。
uint8[4] light_freq_hz             # 每灯呼吸/闪烁频率，Hz；常亮/熄灭时为0。
