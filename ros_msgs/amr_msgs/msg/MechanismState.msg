# /mechanism_state：STM32以20Hz发布的机构状态，接口版本0.4.1。
# 读取物理量前检查对应valid；无效时数值0不表示实际零点或静止。
# 急停/故障可能撤销位置参考；此时高度/角度输出0，主控应显示“位置无效”。

# init_state的状态常量：上电后由STM32依次执行顶升回零、旋转回零。
uint8 INIT=0
uint8 WAITING=1
uint8 HOME_LIFT=2
uint8 HOME_ROTATE=3
uint8 READY=4
uint8 FAULT=5
uint32 uptime_ms                    # STM32本次启动后的运行时间，ms；约49.7天回绕。
uint8 init_state                    # 0初始化、1等待、2顶升回零、3旋转回零、4就绪、5故障。
# 初始化阻塞/失败原因：0无、1启动许可、2顶升回零失败、3旋转回零失败、
# 4安全禁止、5BMS禁止、6反馈异常、7输出异常、8等待本地人工恢复。
uint16 init_reason
bool motion_allowed                # 当前综合运动许可，仅供观测；动作准入仍由STM32实时检查。

# 保留样本年龄用于判断新鲜度；不再提供每轴绝对ROS时间戳。
uint32 lift_sample_age_ms           # 顶升反馈样本年龄，ms；无可用样本为4294967295。
uint32 rotate_sample_age_ms         # 旋转反馈样本年龄，ms；无可用样本为4294967295。

float64 lift_velocity               # 托盘实际垂直速度，m/s；上升为正，下降为负。
float64 rotate_velocity             # 相对车体的实际角速度，rad/s；俯视逆时针为正。
float64 lift_height                 # 相对下端原点的托盘高度，m；工作行程0～0.072m。
float64 rotate_angle                # 相对磁铁中心零点的周期角，rad，范围[0,2π)；逆时针增加，顺时针越过0后接近2π。
bool lift_velocity_valid           # 顶升速度有效；需已建立高度映射且原始反馈新鲜。
bool rotate_velocity_valid         # 旋转速度反馈有效且新鲜。
bool lift_position_valid           # 顶升高度有效且反馈新鲜；与lift_referenced配合检查。
bool rotate_position_valid         # 旋转角度有效且反馈新鲜；与rotate_referenced配合检查。
bool lift_referenced               # 已完成顶升回零并建立下端高度参考。
bool rotate_referenced             # 已扫描零位传感器两边沿并建立中心角度参考。

# 传感器当前检测状态；对应valid为false时不能把false解释为未触发。
bool lift_upper_active             # 顶升上限位触发。
bool lift_lower_active             # 顶升下限位触发。
bool rotate_zero_active            # 旋转零位检测到磁铁；不是禁止继续旋转的方向限位。
bool lift_upper_valid              # 顶升上限位输入有效、新鲜。
bool lift_lower_valid              # 顶升下限位输入有效、新鲜。
bool rotate_zero_valid             # 旋转零位输入有效、新鲜。
bool lift_drive_status_valid       # 顶升驱动器状态字有效。
bool rotate_drive_status_valid     # 旋转驱动器状态字有效。
# 仅在对应*_drive_status_valid为true时解释故障码：
# 0无当前驱动故障、65535(0xffff)驱动状态为FAULT、65534(0xfffe)状态字故障位置1。
# 状态无效时故障码0不能解释为驱动器正常；初始化流程故障另看init_reason。
uint16 lift_fault_code
uint16 rotate_fault_code
