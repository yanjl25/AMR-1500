#!/usr/bin/env bash
set -euo pipefail
if docker inspect amr_ota >/dev/null 2>&1; then
  test "$(docker inspect --format '{{index .Config.Labels "com.docker.compose.project"}}' amr_ota)" = 'amr_ota' || { echo 'Unknown amr_ota exists; stop.' >&2; exit 1; }
fi
export AMR_STM32_IP=192.168.58.100
export AMR_OTA_IMAGE=sha256:9a5c538db53279251220f7ec3767285b9eac4d75f11d5756a6071956da536566
export AMR_OTA_DATA='/home/cat/amr-firmware-tools/ota-data'
exec bash '/home/cat/amr-firmware-tools/releases/20261110-62d9257/tools/ota_rk/start.sh'
