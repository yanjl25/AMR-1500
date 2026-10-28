# 标准轮式里程计 /wheel/odom（0.4.0）

当前0.4.0沿用标准轮式里程计，已取消自定义DriveState及`/drive_state`发布。里程计使用ROS 2 Humble标准`nav_msgs/msg/Odometry`，无需消息格式桥接。TF与传感器融合由算法端负责，STM32不发布TF。

## 输出契约

- Topic：`/wheel/odom`，Best Effort / Volatile，20ms调度（最高50Hz）。仅有新的完整左右位置样本对才发布；静止6063补采约20Hz，不用重复缓存伪造50Hz新测量。
- `header.frame_id=odom`，`child_frame_id=base_link`。当前运动学参考点为两驱动轮中点，初始坐标系在启动原点朝向固定，x前、y左、z上，逆时针偏航为正。
- `pose.pose.position.x/y`：既有编码器积分mm除以1000；z=0。姿态为yaw对应的单位四元数，x/y=0，不将yaw直接填入orientation.z。
- `twist.twist.linear.x`：实际车体线速度mm/s除以1000；`angular.z`：实际角速度mrad/s除以1000。其余速度分量为0；速度表达于车体坐标系。
- 默认frame名称见`config/wheel_odom_config.h`。若算法端base_link原点不是驱动轮中点，需要统一参考点及偏置，单独改名字不能代替坐标变换。

## 时间、有效性与原点

Header时间使用Agent同步后的ROS epoch，并扣除左右位置样本中较老者的采样年龄，不用发布/接收时刻冒充采样时刻。位置对生产端限制两轮偏差30ms；位置与速度各自原始来源均要求100ms以内，速度来自独立最新有效反馈，未承诺与位置严格硬件同步。

连接时同步时间，每10秒以10ms有界尝试再同步；同步失败时只停止里程计发布并每秒再尝试，不改变电机控制；当前版本没有外部机构Action。未同步、来源失效、连续性失效、时间倒退或重复位置样本对均不发布Odometry。系统状态保留诊断，不发布冻结旧位姿或把无效速度置零后当成新测量。

标准消息没有`odom_valid`字段，无效时停止发布。0.4.0的`/system_status`不再提供旧轮式有效位、源年龄或业务seq回执；RK需监视Odometry接收新鲜度和采样时间推进，结合`/firmware_diagnostics`及独立安全状态判断，不能沿用0.3.0字段。数据断档保持原有STM32连续性保护，不因标准化而自动拼接未知位移；MCU重启后会重新建立原点，算法端应结合uptime及诊断重新初始化融合，不跨重启沿用旧原点。

## 协方差

首版为配置中的保守先验，**没有实测噪声标定**，不能据此宣称定位精度：

| 分量 | 初始方差（SI单位） |
| --- | --- |
| pose x/y | 0.01 m² |
| pose yaw | 0.04 rad² |
| twist linear.x | 0.01 (m/s)² |
| twist angular.z | 0.04 (rad/s)² |
| 未独立测量的其他分量 | 1000000 |

非对角项为0。原机械参数、积分与安全控制不变；轮式里程计不补偿地面打滑。算法端按实际模型与后续试验评估/调整协方差，不把默认先验等同于标定结果。

## 部署与诊断迁移

`SystemStatus`增加轮速、车体速度、有效性、序号等诊断，不重复发布位姿。旧联调工具的内部drive记录改为来自SystemStatus；这只是日志分组，不再存在自定义DriveState消息或Topic。精细位姿和Header时间检查直接订阅标准Odometry。

标准消息约700余字节，静态库CUSTOM MTU需1024，可靠流history=2，流缓冲总字节容量与此前512×4一致，实体池数量不减。保留512字节LwIP分链pbuf，不要求单个pbuf容纳整个UDP报文。必须使用同一版本的amr_msgs和新静态库；旧SystemStatus布局与新版不兼容，两端重新构建并重启Agent。

STM32只负责原始标准轮式里程计，算法端直接订阅`/wheel/odom`进行融合与TF发布；本次不开发RK3576应用。
