#!/usr/bin/env bash
set -euo pipefail

# Run from Linux with Docker. This prepares the official Humble builder for
# this CMake/Ninja firmware (the upstream script otherwise expects a Makefile).
firmware_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
build_relative="${AMR_MICROROS_BUILD_DIR:-build/microros}"
case "$build_relative" in build/*) ;; *) echo "Build directory must be under build/" >&2; exit 2;; esac
if [[ "$build_relative" == *..* ]]; then echo "Parent traversal is forbidden" >&2; exit 2; fi
work_dir="$firmware_root/$build_relative"
upstream_dir="$work_dir/upstream"
upstream_commit=bd531b273c1bcd070b3143c5642128ec75a6f04e

mkdir -p "$work_dir"
if [ ! -d "$upstream_dir/.git" ]; then
    git clone --branch humble https://github.com/micro-ROS/micro_ros_stm32cubemx_utils.git "$upstream_dir"
fi
git -c safe.directory="$upstream_dir" -C "$upstream_dir" checkout "$upstream_commit"

generator_dir="$upstream_dir/microros_static_library_ide/library_generation"
# The upstream image installs every recommended ARM library, including a
# 347 MB C++ newlib archive. This build creates a static archive, so headers
# and the cross compiler are sufficient; keep those dependencies explicit.
sed -i -E 's@^apt-get install -y .*gcc-arm-none-eabi.*$@apt-get install -y --no-install-recommends gcc-arm-none-eabi libnewlib-dev libnewlib-arm-none-eabi libstdc++-arm-none-eabi-dev@' \
    "$generator_dir/library_generation.sh"
cp "${AMR_MICROROS_META:-$firmware_root/microros/colcon.meta}" "$generator_dir/colcon.meta"
mkdir -p "$generator_dir/extra_packages/amr_msgs"
cp -R "$firmware_root/ros_msgs/amr_msgs/." "$generator_dir/extra_packages/amr_msgs/"

# Upstream extract_flags.py scans *.mk. CMake/Ninja projects have none, so
# supply the target ABI explicitly. Keep this aligned with cmake/arm-none-eabi.cmake.
cat > "$work_dir/flags.mk" <<'FLAGS'
CFLAGS = -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard -Os --specs=nano.specs -DSTM32F407xx -DUSE_HAL_DRIVER -I/project/config -I/project/interfaces -I/project/vendor/CMSIS/Include -I/project/vendor/CMSIS/Device/ST/STM32F4xx/Include
FLAGS

docker_args=()
if [ "${AMR_DOCKER_HOST_NETWORK:-0}" = 1 ]; then
    # WSL proxy services commonly listen on 127.0.0.1 of the host network.
    docker_args+=(--network host -e HTTP_PROXY -e HTTPS_PROXY
                  -e http_proxy -e https_proxy -e NO_PROXY -e no_proxy)
fi
if [ -n "${AMR_APT_MIRROR:-}" ]; then
    cat > "$work_dir/ubuntu.sources.list" <<APT
deb ${AMR_APT_MIRROR%/} jammy main restricted universe multiverse
deb ${AMR_APT_MIRROR%/} jammy-updates main restricted universe multiverse
deb ${AMR_APT_MIRROR%/} jammy-backports main restricted universe multiverse
deb ${AMR_APT_MIRROR%/} jammy-security main restricted universe multiverse
APT
    docker_args+=(-v "$work_dir/ubuntu.sources.list:/etc/apt/sources.list:ro")
fi

docker run --rm -v "$firmware_root:/project" "${docker_args[@]}" \
    -e MICROROS_LIBRARY_FOLDER="$build_relative/upstream/microros_static_library_ide" \
    microros/micro_ros_static_library_builder:humble

mkdir -p "$work_dir/libmicroros"
cp -R "$upstream_dir/microros_static_library_ide/libmicroros/." "$work_dir/libmicroros/"
python3 "$firmware_root/tools/microros_manifest.py" --lib-dir "$work_dir/libmicroros" \
    --meta "${AMR_MICROROS_META:-$firmware_root/microros/colcon.meta}"
printf 'Library: %s\n' "$work_dir/libmicroros/libmicroros.a"
