#!/usr/bin/env bash
set -eo pipefail
root="$(cd -- "$(dirname -- "$0")/.." && pwd)"
source /opt/ros/humble/setup.bash
command -v colcon >/dev/null || { echo '缺少colcon；可使用rk3576/debug容器构建' >&2; exit 1; }
if [[ -d "$root/ros_msgs/amr_msgs" ]]; then
  package="$root/ros_msgs/amr_msgs"
  workspace="${AMR_SDK_WORKSPACE:-$root/build/rk_sdk_0_4_1}"
else
  package="$root/ros_ws/src/amr_msgs"
  workspace="${AMR_SDK_WORKSPACE:-$root/ros_ws}"
fi
[[ -f "$package/msg/FirmwareDiagnostics.msg" ]] || { echo '不是0.4.1接口源码，请使用配套交付包' >&2; exit 2; }
mkdir -p "$workspace"
cd "$workspace"
colcon build --base-paths "$package" --packages-select amr_msgs --cmake-args -DBUILD_TESTING=OFF
echo "接口构建完成：$workspace/install/setup.bash；请在独立终端source。"
