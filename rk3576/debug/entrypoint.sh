#!/usr/bin/env bash
set -eo pipefail
source /opt/amr_debug/ros-env.sh
exec python3 /opt/amr_debug/amr_debug_monitor.py "$@"
