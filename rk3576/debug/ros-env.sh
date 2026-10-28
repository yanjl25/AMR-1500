# Sourced by interactive Bash, login shells and BASH_ENV. No processes start here.
if [[ ${_AMR_ROS_ENV_READY:-0} != 1 ]]; then
    source /opt/ros/humble/setup.bash || return
    source /opt/amr_sdk/install/setup.bash || return
    _AMR_ROS_ENV_READY=1
fi
unset CYCLONEDDS_URI
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export FASTRTPS_DEFAULT_PROFILES_FILE=/opt/amr_debug/fastdds_udp_only.xml
export ROS_LOG_DIR=/tmp/ros_logs
