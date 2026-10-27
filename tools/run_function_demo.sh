#!/usr/bin/env bash
set -euo pipefail

run_id="${1:?usage: run_function_demo.sh RUN_ID OUTPUT_RELATIVE_PATH FIRST_ACTION_ID}"
out_rel="${2:?usage: run_function_demo.sh RUN_ID OUTPUT_RELATIVE_PATH FIRST_ACTION_ID}"
first_action_id="${3:?usage: run_function_demo.sh RUN_ID OUTPUT_RELATIVE_PATH FIRST_ACTION_ID}"
if [[ ! "$run_id" =~ ^[A-Za-z0-9_-]{1,40}$ ]]; then
    echo "Invalid run ID: use 1-40 letters, digits, '_' or '-'" >&2
    exit 2
fi
if [[ ! "$out_rel" =~ ^docs/demo-captures/[0-9]{8}/demo-[A-Za-z0-9_-]{1,40}$ ]]; then
    echo "Invalid evidence directory" >&2
    exit 2
fi
if [[ ! "$first_action_id" =~ ^[1-9][0-9]{0,9}$ ]] || (( first_action_id >= 4294967279 )); then
    echo "Invalid first action ID: expected 1..4294967278" >&2
    exit 2
fi
if [[ -e "/mnt/e/200 project/45 AMR/$out_rel/client.json" ]]; then
    echo "Result already exists: $out_rel/client.json" >&2
    exit 3
fi

docker run --rm -i --name "amr-function-demo-${run_id}" --network host --ipc host \
    -e ROS_DOMAIN_ID=0 -e ROS_LOCALHOST_ONLY=0 \
    -e RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
    -e FASTRTPS_DEFAULT_PROFILES_FILE=/amr/firmware/tools/fastdds_udp_only.xml \
    -v '/mnt/e/200 project/45 AMR:/amr' \
    -v /tmp/amr_rotate_contract_ws_20261016:/work:ro \
    --entrypoint /bin/bash amr-lift-ros-bench:humble -lc \
    'set -e; source /opt/ros/humble/setup.bash; source /work/install/setup.bash; exec python3 -u /amr/firmware/tools/amr_function_demo.py --execute --prepare-lift-home --first-action-id "$2" --out "/amr/$1/client.json"' \
    _ "$out_rel" "$first_action_id"
