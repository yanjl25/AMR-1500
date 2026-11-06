# 命令来源只读观察器

旧版Humble的rclpy执行器不向回调提供MessageInfo。此独立rclcpp进程只订阅
`/cmd_vel`和`/mechanism_cmd`，不创建发布者或服务客户端，不启动Agent。
它把每条接收到的命令的RMW发布者GID输出为JSONL，并每100ms输出单调时钟心跳。
90秒后退出；Python距离试验工具也会在收尾时终止自己启动的这个子进程。

源码：`observer.cpp`；构建：`CMakeLists.txt`。依赖现有rclcpp、geometry_msgs及
配套amr_msgs，不修改系统ROS或业务工作区。部署在调试容器records挂载内：

```bash
source /opt/amr_debug/ros-env.sh
cmake -S /records/command-source-20261106 -B /records/command-source-20261106/build
cmake --build /records/command-source-20261106/build -j2
python3 /records/amr_ground_distance_test.py --preflight --out /records/新轮次-preflight.jsonl
```

距离工具只允许自身/cmd_vel发布者GID；所有机构命令、其他/未知GID（包括零速或
相同速度）都中止。5秒静默只作为启动前观察条件，运行中仍持续检查来源及心跳。
心跳超过0.5秒、观察器退出或记录非法均拒绝继续；自己尚未发布时任何命令均为外来。
旁路BEST_EFFORT订阅不能保证每条消息都被观察，也不能阻止STM32先收到外来命令，
因此这是试验冲突检测，不是互斥控制权或硬件安全联锁。现场必须真正暂停其他端发送。

2026-11-06：RK容器编译通过；只读预检03在约1.9秒收到外来机构命令而中止，证明
真实ROS来源接收及拒绝路径已运行。尚未实际创建试验发布者、验证自身GID回环或运行8米。
此前Python双参数回调在预检02报兼容性错误而停止，无运动命令。主机4项测试覆盖来源
判定、观察器退出/心跳陈旧、非法输入及滞后模型；不替代真实车辆验证。
