#!/usr/bin/env bash
# WSL2 + WSLg, ROS 2 Lyrical / Gazebo Jetty. Run from the WSL distribution.
set -eu
repo=$(cd "$(dirname "$0")/../.." && pwd)
image=${ROS_IMAGE:-osrf/ros@sha256:e6b1cb530b65588279681db53784e264ce5cf83f2cc33e689d27d6024d7f3ebe}
: "${DISPLAY:?WSLg DISPLAY is required}"

exec docker run --rm --init --name "${SIM_NAME:-autorace-sim}" \
  --network none --shm-size 1g --device /dev/dxg --device /dev/dri \
  -v /usr/lib/wsl:/usr/lib/wsl:ro -v /tmp/.X11-unix:/tmp/.X11-unix:ro \
  -e DISPLAY -e LD_LIBRARY_PATH=/usr/lib/wsl/lib \
  -e GALLIUM_DRIVER=d3d12 \
  -e MESA_D3D12_DEFAULT_ADAPTER_NAME="${MESA_D3D12_DEFAULT_ADAPTER_NAME:-NVIDIA}" \
  -e FASTDDS_DEFAULT_PROFILES_FILE=/ws/tools/docker/fastdds.xml \
  -e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST -e GZ_IP=127.0.0.1 \
  -e OPENBLAS_NUM_THREADS=1 \
  -v "$repo/src:/ws/src:ro" -v "$repo/tools:/ws/tools:ro" -w /ws \
  "$image" bash -ec '
    colcon build --symlink-install --packages-up-to robocar_lane lidar_perception motion_control
    source install/setup.bash
    exec ros2 launch robocar_lane robocar_lane.launch.py "$@"
  ' autorace "$@"
