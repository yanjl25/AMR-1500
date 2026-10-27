#!/bin/bash
set -eo pipefail
source /opt/ros/humble/setup.bash
cd /tmp
mkdir -p amr-v4-final-native/src
cp -R /project/ros_msgs/amr_msgs amr-v4-final-native/src/
cd amr-v4-final-native
colcon build --packages-select amr_msgs --cmake-args -DBUILD_TESTING=OFF
source install/setup.bash
export ROS_DOMAIN_ID=97 ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export FASTRTPS_DEFAULT_PROFILES_FILE=/project/tools/fastdds_udp_only.xml
export AMR_VELOCITY_TEST_OUT=/project/build/velocity_topics_final_20261021/ros-isolated
unset CYCLONEDDS_URI
python3 /project/tests/ros/test_velocity_topics_isolated.py
