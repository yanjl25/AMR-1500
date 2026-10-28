# 在RK业务容器中source；只加载ROS和业务工作区，不启动节点或发布命令。
source /opt/ros/humble/setup.bash || return
source /amr_ws/chassis_ws/install/setup.bash || return
