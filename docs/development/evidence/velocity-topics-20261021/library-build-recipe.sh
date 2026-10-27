#!/bin/bash
set -eo pipefail
cd /uros_ws
source /opt/ros/humble/setup.bash
source install/local_setup.bash
base=/project/build/microros_velocity_topics_20261021/upstream/microros_static_library_ide
# This script runs exclusively in the new cache-derived build container.
# Keep every historical host library and the old container unchanged.
for target in /uros_ws/firmware/build /uros_ws/firmware/mcu_ws/build /uros_ws/firmware/mcu_ws/install /uros_ws/firmware/mcu_ws/log /uros_ws/firmware/mcu_ws/extra_packages/amr_msgs; do
    case "$target" in /uros_ws/firmware/*) rm -rf -- "$target";; *) exit 2;; esac
done
cp -R /project/ros_msgs/amr_msgs /uros_ws/firmware/mcu_ws/extra_packages/amr_msgs
export TOOLCHAIN_PREFIX=/usr/bin/arm-none-eabi-
export RET_CFLAGS='-mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard -Os -ffunction-sections -fdata-sections --specs=nano.specs -DENOTSUP=1 -DECANCELED=1 -DEOWNERDEAD=1 -DENOTRECOVERABLE=1 -DSTM32F407xx -DUSE_HAL_DRIVER -I/project/config -I/project/interfaces -I/project/vendor/CMSIS/Include -I/project/vendor/CMSIS/Device/ST/STM32F4xx/Include'
printf 'RET_CFLAGS=%s\n' "$RET_CFLAGS"
ros2 run micro_ros_setup build_firmware.sh "$base/library_generation/toolchain.cmake" "$base/library_generation/colcon.meta"
mkdir -p "$base/libmicroros/include"
cp -R firmware/build/include/. "$base/libmicroros/include/"
cp firmware/build/libmicroros.a "$base/libmicroros/"
find "$base/libmicroros/include" -name '*.c' -delete
cd firmware/mcu_ws
while read -r package _; do
    nested="$base/libmicroros/include/$package/$package"
    if [ -d "$nested" ]; then
        cp -R "$nested/." "$base/libmicroros/include/$package/"
        rm -rf -- "$nested"
    fi
done < <(colcon list)
mkdir -p /project/build/microros_velocity_topics_20261021/libmicroros
cp -R "$base/libmicroros/." /project/build/microros_velocity_topics_20261021/libmicroros/
