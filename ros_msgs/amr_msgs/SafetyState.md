# SafetyState 接口约定（0.4.1）

STM32 → RK3576，20Hz、Best Effort / Volatile。用于监控、记录和业务决策，本地急停/防撞/方向禁止不依赖ROS链路。

0.4.1删除di_bits、do_bits、safety_latches、blocked_directions，改为独立布尔字段；不改变STM32内部位掩码或本地安全逻辑。完整字段及逐字段中文注释见[SafetyState.msg](msg/SafetyState.msg)。

| 分组 | 字段及语义 |
| --- | --- |
| 新鲜度 | uptime_ms为本次启动运行时间；data_valid要求已采样、DI/DO读取成功且源年龄<100ms。false时其他字段均不能用于当前安全判断。 |
| 当前输入 | lift_upper_active(IN00)、lift_lower_active(IN01)、rotate_zero_active(IN02)、reset_button_pressed(IN03)、bumper_front_active(IN10)、bumper_rear_active(IN11)、input_in12_active(IN12)、estop_pressed(IN13)。已去抖和按极性归一化，true表示触发。 |
| 当前输出 | output_out00_enabled～output_out07_enabled，对应OUT00～OUT07的MCU输出锁存回读。true为高电平/使能，不能证明继电器/负载动作。OUT00为BMS保持回路，OUT07为KA1充电允许。 |
| 事件锁存 | estop_latched、bumper_front_latched、bumper_rear_latched、bms_offline_latched、low_battery_latched。输入或通信恢复后仍保持，需本地IN03确认恢复。 |
| 底盘方向禁止 | chassis_forward_blocked、chassis_reverse_blocked、chassis_cw_blocked、chassis_ccw_blocked；true表示禁止对应方向。 |
| 机构方向禁止 | lift_up_blocked、lift_down_blocked、rotate_cw_blocked、rotate_ccw_blocked；true表示禁止对应方向。 |

例如急停按下时estop_pressed=true且estop_latched=true；释放按钮后estop_pressed=false，但estop_latched可继续为true，禁止方向保持。data_valid=true只证明采样正常，不表示安全放行。方向禁止全false也不能替代启动监督/机构回零许可。

BMS首次上线后失联或样本过期会锁存bms_offline_latched；有效SOC≤5%锁存low_battery_latched。SOC恢复>5%、通信恢复后仍需本地人工确认，停车维持机构保持。上电尚无BMS样本时禁止运动，但不伪造已发生的BMS失联/低电事件。

IN03为常开按钮，按下接输入GND、松开断开；不参与方向表决。仅输入映射和消息表达发生变化，既有本地复位准入/急停锁存/低电保护不变。

本版本interface_version=401；消息布局与0.4.0不兼容，必须重建RK SDK、micro-ROS静态库和固件，并协调重启Agent清理旧实体。2026-10-22已配套部署RK接口并烧录0x3a2da044，急停保持只读接机通过；运动及释放转换不在本轮验证范围。
