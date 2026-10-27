# micro-ROS 0.4.0速度Topic固件

当前生成源码为amr_msgs 0.4.0：底盘原生geometry_msgs/Twist，机构自定义双轴速度，6状态发布/3命令订阅，无外部ROS Action。机械控制/驱动继续使用定点；double只用于SI输入和状态编解码边界。字段/时序唯一见[接口契约](../docs/development/04-接口契约设计.md#velocity-topic-v4)。

Linux/WSL需Docker、Git、Python3及pyelftools。采用固定的上游工具提交bd531b273c1bcd070b3143c5642128ec75a6f04e；消息/meta修改后必须使用新干净目录。可使用：

```bash
AMR_MICROROS_BUILD_DIR=build/microros_velocity_topics_20261021 AMR_MICROROS_META="$PWD/microros/colcon-velocity-topics.meta"   bash tools/build_microros.sh
```

容器内下载依赖受网络影响；本轮实际复用了历史构建容器的固定源码缓存，清空新容器的输出后从头编译。M4 hard-float标志必须显式传入RET_CFLAGS，不能只定义TOOLCHAIN_PREFIX；本轮交叉链接曾检出此ABI问题并已重建。缓存重建脚本、日志与镜像身份保存在交付证据中。新构建没有覆盖历史库。

microros_manifest.py逐一验证每个归档成员是ARM32小端、v7E-M/Thumb2/FPv4 hard-float，并记录库、实际生成msg和meta的SHA256及编译器注释。目标配置会拒绝缺清单、旧版本、库哈希、msg或meta不匹配，不能用头文件存在来假定库配套。

Windows从firmware目录交叉构建：

```powershell
cmake -S . -B build/target_velocity_topics_20261021 -G Ninja `
  '-DCMAKE_TOOLCHAIN_FILE=E:/200 project/45 AMR/firmware/cmake/arm-none-eabi.cmake' `
  -C cmake/rk-velocity-topics.cmake
cmake --build build/target_velocity_topics_20261021
```

默认Agent为RK 192.168.58.2:8888，STM32 192.168.58.100。新版本关闭固定PC UDP日志，保留必要本地/串口故障事件。CUSTOM MTU1024、可靠流history2；池上限8 pub、4 sub、1服务/1客户端保留、12 Topic、1 wait set，实际6 pub/3 sub/无ROS服务。Humble CDR实测Twist52、机构命令20、机构状态90、诊断208、带固定frame的Odometry724字节，均小于MTU；这不是目标并发/堆栈验收。

最新源码主机55/55、UDP-only隔离ROS及ARM完整构建通过，0.4.0 / 0x918f99a3离线验证包已冻结，未烧录。历史fb40b06b候选不再使用；最新ARM产物在build/target_velocity_final_20261021。RK最新ARM64只读调试镜像已部署，SDK摘要/CDR及完整UDP-only隔离ROS通过；真实新固件接机尚未执行。详见[本轮交付](../docs/development/11-开发交付与验证记录.md#velocity-topics-delivery)及[rk3576说明](../rk3576/README.md)。旧0.3.0 Action实测只对旧冻结固件有效；不以主机模型或隔离DDS替代目标运动、停车、长时间运行和对地保持验证。
