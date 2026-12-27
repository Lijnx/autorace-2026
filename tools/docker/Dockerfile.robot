# Optional local archive directory supplied with --build-context robot_sources=...
FROM scratch AS robot_sources

# Official ROS base, multi-arch manifest (linux/amd64, linux/arm64).
FROM ros:lyrical-ros-base-resolute@sha256:2c189bf7c3778598c7e3146caaad8a5bef6c68a35994656ba1374248e8bab65f AS drivers

SHELL ["/bin/bash", "-eo", "pipefail", "-c"]
ARG UBUNTU_MIRROR
# Keep completed downloads on the builder if Wi-Fi drops during an install.
RUN --mount=type=cache,target=/var/cache/apt/archives,sharing=locked \
    if [[ -n "$UBUNTU_MIRROR" ]]; then \
      sed -i "s|^URIs: .*|URIs: ${UBUNTU_MIRROR%/}/|" /etc/apt/sources.list.d/ubuntu.sources; \
    fi && \
    mv /etc/apt/apt.conf.d/docker-clean /tmp/docker-clean && \
    apt-get -o Acquire::Retries=3 update --error-on=any && \
    DEBIAN_FRONTEND=noninteractive apt-get -o Acquire::Retries=4 install -y --no-install-recommends \
      libspdlog-dev python3-numpy python3-opencv python3-pytest python3-yaml \
      ros-lyrical-cv-bridge ros-lyrical-micro-ros-msgs ros-lyrical-rmw-fastrtps-cpp \
      ros-lyrical-tf2-ros-py ros-lyrical-v4l2-camera ros-lyrical-xacro \
      unzip v4l-utils && mv /tmp/docker-clean /etc/apt/apt.conf.d/ && rm -rf /var/lib/apt/lists/*

# Course hardware stack, isolated from the team's frequently changing code.
WORKDIR /opt/ardu_ws
COPY tools/docker/robot-deps.sh /tmp/robot-deps.sh
RUN --mount=type=bind,from=robot_sources,target=/archives \
    bash /tmp/robot-deps.sh && rm /tmp/robot-deps.sh

FROM drivers
WORKDIR /ws
COPY src/lane_vision src/lane_vision
COPY src/robocar_lane src/robocar_lane
COPY src/robocar_hardware src/robocar_hardware
RUN source /opt/ros/lyrical/setup.bash && source /opt/ardu_ws/install/local_setup.bash && \
    colcon build --symlink-install --packages-select lane_vision robocar_lane robocar_hardware && \
    colcon test --return-code-on-test-failure && colcon test-result --verbose

ENV HOME=/tmp/robot OPENBLAS_NUM_THREADS=1
COPY --chmod=755 tools/docker/robot-entrypoint.sh /usr/local/bin/robot-entrypoint
USER 1000:1000
ENTRYPOINT ["robot-entrypoint"]
CMD ["ros2", "launch", "robocar_hardware", "preview.launch.py"]
