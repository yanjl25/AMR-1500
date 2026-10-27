#!/usr/bin/env bash
# Independent Compose project; no business/Agent restart, publishers or auto-HOME.
set -eo pipefail

usage() {
  cat <<'HELP'
用法：bash amr-debug.sh [start|shell|check|monitor [秒数]|status|stop]
  start     启动一个常驻空闲调试容器（默认）；不运行监视器
  shell     自动启动并进入终端，已加载ROS/SDK与UDP-only环境
  check     自动启动并检查容器用户、ROS环境和消息SDK；不创建ROS节点
  monitor   显式运行只读监视器，默认60秒，记录到宿主records目录
  status    查看独立调试服务状态
  stop      仅停止独立调试服务，保留记录
HELP
}
fail() { printf '%s\n' "$*" >&2; exit 2; }
action=${1:-start}
case "$action" in
  help|-h|--help) usage; exit 0 ;;
  start|shell|check|status|stop) [[ $# -le 1 ]] || fail '此操作不接受额外参数' ;;
  monitor) [[ $# -le 2 ]] || fail 'monitor只接受可选秒数' ;;
  *) usage >&2; exit 2 ;;
esac
seconds=${2:-60}
if [[ $action == monitor ]]; then
  [[ $seconds =~ ^[1-9][0-9]{0,4}$ ]] && ((10#$seconds <= 86400)) || fail '监视时长必须为1～86400的整数秒'
fi

script=$(readlink -f -- "${BASH_SOURCE[0]}")
folder=$(cd -- "$(dirname -- "$script")" && pwd)
root=$(cd -- "$folder/../.." && pwd)
command -v docker >/dev/null || fail '缺少docker'
docker compose version >/dev/null
if [[ -r "$root/manifest.json" ]]; then
  command -v python3 >/dev/null || fail '读取冻结清单需要python3'
  expected=$(python3 - "$root/manifest.json" <<'PY'
import json, sys
d=json.load(open(sys.argv[1], encoding='utf-8'))['firmware']
assert d['interface_version']==401, '需要0.4.1接口清单'
print(d['build_id'])
PY
  )
  [[ -z ${AMR_FIRMWARE_BUILD_ID:-} || $AMR_FIRMWARE_BUILD_ID == "$expected" ]] || fail '环境build_id与此目录的冻结清单不一致'
  export AMR_FIRMWARE_BUILD_ID=$expected
fi
[[ ${AMR_FIRMWARE_BUILD_ID:-} =~ ^0x[0-9a-fA-F]{8}$ ]] || fail '缺少冻结manifest.json；请显式设置AMR_FIRMWARE_BUILD_ID=0x加8位十六进制'
export AMR_DEBUG_RECORDS=${AMR_DEBUG_RECORDS:-$root/records}
[[ $AMR_DEBUG_RECORDS == /* ]] || fail 'AMR_DEBUG_RECORDS必须是绝对路径'
case "$action" in start|shell|check|monitor) mkdir -p -- "$AMR_DEBUG_RECORDS" ;; esac
if [[ -d $AMR_DEBUG_RECORDS ]]; then
  owner_uid=$(stat -Lc '%u' -- "$AMR_DEBUG_RECORDS")
  owner_gid=$(stat -Lc '%g' -- "$AMR_DEBUG_RECORDS")
else
  owner_uid=$(id -u); owner_gid=$(id -g)
fi
export AMR_DEBUG_UID=${AMR_DEBUG_UID:-$owner_uid}
export AMR_DEBUG_GID=${AMR_DEBUG_GID:-$owner_gid}
[[ $AMR_DEBUG_UID =~ ^[0-9]+$ && $AMR_DEBUG_GID =~ ^[0-9]+$ ]] || fail 'UID/GID必须为非负整数'
# Base Compose requires these fields; console mode overrides its command.
export AMR_DEBUG_RECORD_NAME=console-unused.jsonl
export AMR_DEBUG_SECONDS=60
project=${AMR_DEBUG_PROJECT:-amr-debug}
[[ $project =~ ^[a-z0-9][a-z0-9_-]*$ ]] || fail '独立Compose项目名无效'
compose=(docker compose -p "$project" -f "$folder/compose.debug.yaml")
if [[ -f "$folder/compose.deployed.yaml" ]]; then
  compose+=(-f "$folder/compose.deployed.yaml")
fi
compose+=(-f "$folder/compose.console.yaml" --profile debug)

start_service() {
  "${compose[@]}" up -d --no-deps --no-build --pull never amr-debug
}
ensure_service() {
  local cid role
  cid=$("${compose[@]}" ps --status running -q amr-debug)
  if [[ -z $cid ]]; then
    start_service
    cid=$("${compose[@]}" ps --status running -q amr-debug)
  fi
  role=$(docker inspect "$cid" --format '{{index .Config.Labels "amr.debug.role"}}')
  [[ $role == console ]] || fail '现有服务不是空闲调试容器；请先核对，再显式执行start切换'
}
setup='source /opt/amr_debug/ros-env.sh'
case "$action" in
  start)
    start_service
    printf '调试容器已启动。进入：bash %q shell\n' "$script"
    ;;
  shell)
    ensure_service
    "${compose[@]}" exec amr-debug /bin/bash --noprofile --norc -c "$setup && exec /bin/bash --noprofile --norc -i"
    ;;
  check)
    ensure_service
    "${compose[@]}" exec -T amr-debug /bin/bash --noprofile --norc -c "$setup && exec python3 -c 'import os; from amr_msgs.msg import MechanismCommand, FirmwareDiagnostics; from geometry_msgs.msg import Twist; print(\"SDK导入通过；UID:GID=%s:%s，ROS_DOMAIN_ID=%s\" % (os.getuid(), os.getgid(), os.environ.get(\"ROS_DOMAIN_ID\"))); print(MechanismCommand.get_fields_and_field_types())'"
    ;;
  monitor)
    ensure_service
    record="readonly-$(date -u +%Y%m%d-%H%M%S-%N)-$$.jsonl"
    printf '只读记录：%s/%s\n' "$AMR_DEBUG_RECORDS" "$record"
    "${compose[@]}" exec -T amr-debug /bin/bash --noprofile --norc -c "$setup && exec python3 /opt/amr_debug/amr_debug_monitor.py --build-id \"\$1\" --seconds \"\$2\" --out \"\$3\"" monitor "$AMR_FIRMWARE_BUILD_ID" "$seconds" "/records/$record"
    ;;
  status) "${compose[@]}" ps -a amr-debug ;;
  stop) "${compose[@]}" stop amr-debug ;;
esac
