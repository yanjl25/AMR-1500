#!/usr/bin/env bash
set -eo pipefail
script_dir="$(cd -- "$(dirname -- "$0")" && pwd)"
source "$script_dir/env.sh"
if [[ -n "${AMR_AGENT_SETUP:-}" ]]; then
  source "$AMR_AGENT_SETUP"
fi
ros2 pkg prefix micro_ros_agent >/dev/null || {
  echo '尚无可运行的Humble micro_ros_agent；若从源码安装，请设置AMR_AGENT_SETUP指向其install/setup.bash' >&2
  exit 1
}
exec ros2 run micro_ros_agent micro_ros_agent udp4 --port 8888
