#!/usr/bin/env bash
set -euo pipefail
ota_script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
: "${AMR_STM32_IP:?请先设置已核实的STM32 IP；不会自动选择设备}"
export AMR_OTA_DATA="${AMR_OTA_DATA:-$ota_script_dir/data}"
mkdir -p -- "$AMR_OTA_DATA"
if [[ "$(id -u)" != "1000" || "$(id -g)" != "1000" ]]; then
  echo "当前配置使用UID/GID 1000:1000；请先核实数据目录权限及compose用户。" >&2
  exit 1
fi
docker compose -p amr_ota -f "$ota_script_dir/docker-compose.yml" config --quiet
docker compose -p amr_ota -f "$ota_script_dir/docker-compose.yml" up -d --pull never amr-ota
echo "只启动独立amr_ota只读服务（query/status）；拒绝上传、登记、取消和重启，不启动Agent。"
