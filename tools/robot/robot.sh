#!/usr/bin/env bash
# On-board diagnostics. Never forward the Pixhawk serial port or the host network.
set -eo pipefail
repo=$(cd "$(dirname "$0")/../.." && pwd)
cd "$repo"
image=${ROBOT_IMAGE:-autorace-robot:lyrical}
mode=${1:-help}
case "$mode" in
  build)
    if [[ -z ${UBUNTU_MIRROR+x} && -f local/ubuntu-mirror ]]; then
      export UBUNTU_MIRROR
      UBUNTU_MIRROR=$(<local/ubuntu-mirror)
    fi
    exec docker build --build-arg UBUNTU_MIRROR -f tools/docker/Dockerfile.robot -t "$image" .
    ;;
  check)
    exec docker exec -i autorace-preview robot-entrypoint python3 - < tools/robot/check.py
    ;;
  preview|camera|offline) ;;
  *)
    echo "Usage: bash tools/robot/robot.sh {build|offline|camera|preview|check}" >&2
    exit 2
    ;;
esac

flags=(--rm --init --pull never --name autorace-preview --network none --shm-size 256m
  --cap-drop ALL --security-opt no-new-privileges)
args=(ros2 launch robocar_hardware preview.launch.py)
if [[ -n ${ROS_DOMAIN_ID:-} ]]; then
  flags+=(-e ROS_DOMAIN_ID)
fi

device() {
  if [[ ! -c $1 ]]; then
    echo "Missing character device: $1" >&2
    exit 1
  fi
  flags+=(--device "$1:$2:rw" --group-add "$(stat -Lc %g "$1")")
}
if [[ $mode == offline ]]; then
  args+=(camera:=false)
else
  video=${VIDEO_DEVICE:-/dev/video0}
  device "$video" /dev/video0
  # V4L2 video capture devices have major 81 (hex 51).
  [[ $(stat -Lc %t "$video") == 51 ]] || { echo "Invalid video device: $video" >&2; exit 1; }
fi
if [[ $mode == preview ]]; then
  device /dev/ttyS0 /dev/ttyS0
  # Linux ttyS0 is major 4, minor 64. Reject an alias to another UART.
  [[ $(stat -Lc '%t:%T' /dev/ttyS0) == 4:40 ]] || { echo "Invalid lidar port" >&2; exit 1; }
else
  args+=(lidar:=false)
fi
if [[ -f local/camera.local.yaml ]]; then
  flags+=(-v "$repo/local/camera.local.yaml:/camera.yaml:ro")
  args+=(camera_info_url:=file:///camera.yaml)
fi
if [[ -f local/lane.local.yaml ]]; then
  flags+=(-v "$repo/local/lane.local.yaml:/lane.yaml:ro")
  args+=(params_file:=/lane.yaml)
fi
exec docker run "${flags[@]}" "$image" "${args[@]}"
