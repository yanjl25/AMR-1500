#!/usr/bin/env bash
set -euo pipefail
docker run --rm --name amr-rotate-work70-simulation-20261019 --network none --ipc private \
  -e CYCLONEDDS_URI=file:///amr/firmware/build/rotate_work100_20261019_01/cyclone.xml \
  -e ROS_DOMAIN_ID=77 -e ROS_LOCALHOST_ONLY=0 -e RMW_IMPLEMENTATION=rmw_cyclonedds_cpp \
  -e SIMULATION_RUN=simulation-02 \
  -v '/mnt/e/200 project/45 AMR:/amr' -v /tmp/amr_rotate_contract_ws_20261016:/work:ro \
  --entrypoint /bin/bash amr-lift-ros-bench:humble -lc \
  'set -e; source /opt/ros/humble/setup.bash; source /work/install/setup.bash; python3 /amr/firmware/build/rotate_work100_20261019_01/client.py --dry-run; exec python3 -u /amr/firmware/build/rotate_work100_20261019_01/test_humble_client.py' \
  2>&1 | tee '/mnt/e/200 project/45 AMR/firmware/build/rotate_work100_20261019_01/simulation.log'
