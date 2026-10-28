ARG ROS_IMAGE=ros:humble-ros-base-jammy
FROM ${ROS_IMAGE} AS sdk
SHELL ["/bin/bash", "-c"]
RUN if ! command -v colcon >/dev/null || [ ! -d /opt/ros/humble/share/rosidl_default_generators ]; then \
    apt-get update && apt-get install -y --no-install-recommends \
    python3-colcon-common-extensions ros-humble-rosidl-default-generators \
    ros-humble-geometry-msgs ros-humble-nav-msgs && rm -rf /var/lib/apt/lists/*; fi
WORKDIR /opt/amr_sdk
COPY ros_msgs/amr_msgs src/amr_msgs
RUN source /opt/ros/humble/setup.bash && colcon build --packages-select amr_msgs \
    --cmake-args -DBUILD_TESTING=OFF

FROM ${ROS_IMAGE}
ARG AMR_DEBUG_UID=1000
ARG AMR_DEBUG_GID=1000
SHELL ["/bin/bash", "-c"]
RUN source /opt/ros/humble/setup.bash && \
    if ! python3 -c 'import rclpy; from nav_msgs.msg import Odometry; from geometry_msgs.msg import Twist; import rosidl_runtime_py'; then \
    apt-get update && apt-get install -y --no-install-recommends \
    ros-humble-rclpy ros-humble-nav-msgs ros-humble-geometry-msgs ros-humble-rosidl-runtime-py \
    && rm -rf /var/lib/apt/lists/*; fi
COPY --from=sdk /opt/amr_sdk/install /opt/amr_sdk/install
COPY tools/amr_debug_monitor.py /opt/amr_debug/amr_debug_monitor.py
COPY tools/fastdds_udp_only.xml /opt/amr_debug/fastdds_udp_only.xml
COPY rk3576/debug/entrypoint.sh /opt/amr_debug/entrypoint.sh
COPY rk3576/debug/ros-env.sh /opt/amr_debug/ros-env.sh
RUN getent group "${AMR_DEBUG_GID}" >/dev/null || groupadd --gid "${AMR_DEBUG_GID}" amr_debug
RUN getent passwd "${AMR_DEBUG_UID}" >/dev/null || \
    useradd --uid "${AMR_DEBUG_UID}" --gid "${AMR_DEBUG_GID}" --create-home \
    --home-dir /home/amr_debug --shell /bin/bash amr_debug
RUN mkdir -p /home/amr_debug && \
    printf '\nsource /opt/amr_debug/ros-env.sh\n' >> /etc/bash.bashrc && \
    printf 'source /opt/amr_debug/ros-env.sh\n' > /etc/profile.d/amr-debug.sh && \
    printf 'source /opt/amr_debug/ros-env.sh\n' > /home/amr_debug/.bashrc && \
    chown -R "${AMR_DEBUG_UID}:${AMR_DEBUG_GID}" /home/amr_debug
ENV HOME=/home/amr_debug BASH_ENV=/opt/amr_debug/ros-env.sh HISTFILE=/tmp/amr_debug_bash_history
WORKDIR /opt/amr_debug
ENTRYPOINT ["/bin/bash", "/opt/amr_debug/entrypoint.sh"]
CMD ["--help"]
