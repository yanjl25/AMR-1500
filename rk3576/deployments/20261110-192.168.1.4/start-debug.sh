#!/usr/bin/env bash
set -euo pipefail
if docker inspect amr_debug >/dev/null 2>&1; then
  test "$(docker inspect --format '{{index .Config.Labels "amr.tools.release"}}' amr_debug)" = '20261110-62d9257' || { echo 'Unknown amr_debug exists; stop.' >&2; exit 1; }
fi
exec docker compose -p amr-debug -f '/home/cat/amr-firmware-tools/releases/20261110-62d9257/compose.debug.yml' up -d --no-deps --no-build --pull never amr-debug
