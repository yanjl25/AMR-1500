#!/usr/bin/env bash
set -euo pipefail
umask 077
folder=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
export AMR_HISTORY_ROOT=${AMR_HISTORY_ROOT:-/home/cat/amr-firmware-tools/records/history}
compose=(docker compose -p amr-recorder -f "$folder/compose.recorder.yaml")
case ${1:-status} in
 start)
   mkdir -p -- "$AMR_HISTORY_ROOT"
   [[ -w $AMR_HISTORY_ROOT ]] || { echo '日志目录不可写，先配置用户权限' >&2; exit 2; }
   "${compose[@]}" up -d --no-deps amr-recorder ;;
 stop) "${compose[@]}" stop amr-recorder ;;
 status) "${compose[@]}" ps; [[ ! -f $AMR_HISTORY_ROOT/status.json ]] || cat "$AMR_HISTORY_ROOT/status.json" ;;
 export)
   [[ $# == 2 ]] || { echo '用法：amr-recorder.sh export /外部目录/日志包.tar.gz' >&2; exit 2; }
   echo '导出前暂停本记录器；导出完成后请显式start恢复。'
   "${compose[@]}" stop amr-recorder
   python3 "$folder/main.py" --root "$AMR_HISTORY_ROOT" export "$2" ;;
 verify) python3 "$folder/main.py" --root "$AMR_HISTORY_ROOT" verify ;;
 *) echo '用法：amr-recorder.sh start|stop|status|verify|export <包路径>' >&2; exit 2 ;;
esac
