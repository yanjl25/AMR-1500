#!/usr/bin/env bash
# Source only in a dedicated debug shell. Does not restart business/Agent.
AMR_HANDOFF_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/humble/setup.bash
AMR_SDK_WORKSPACE="${AMR_SDK_WORKSPACE:-$AMR_HANDOFF_ROOT/build/rk_sdk_0_4_1}"
if [[ ! -f "$AMR_SDK_WORKSPACE/install/setup.bash" ]]; then
  echo "缺少0.4.1 SDK：先执行rk3576/build_interfaces.sh或使用debug容器" >&2
  return 1 2>/dev/null || exit 1
fi
source "$AMR_SDK_WORKSPACE/install/setup.bash"
python3 -c 'from amr_msgs.msg import FirmwareDiagnostics, MechanismCommand' || { return 2 2>/dev/null || exit 2; }
export AMR_HANDOFF_ROOT ROS_DOMAIN_ID=0 ROS_LOCALHOST_ONLY=0
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
unset CYCLONEDDS_URI
export FASTRTPS_DEFAULT_PROFILES_FILE="$AMR_HANDOFF_ROOT/tools/fastdds_udp_only.xml"
