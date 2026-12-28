#!/usr/bin/env bash
# Preview and the Pixhawk bench have separate containers, devices and ROS graphs.
set -eo pipefail
repo=$(cd "$(dirname "$(readlink -f "$0")")/../.." && pwd)
cd "$repo"
image=${ROBOT_IMAGE:-autorace-robot:lyrical}
mode=${1:-help}
case "$mode" in
  prepare-race|race|diagnose-start)
    if [[ $# != 1 && ! ($mode == race && $# == 2 && $2 == --parking) ]]; then
      echo 'Использование: robot prepare-race, robot diagnose-start или robot race [--parking]' >&2
      exit 2
    fi
    export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-23}
    exec bash tools/robot/bench.sh autorace-robot:lap "$@"
    ;;
  fetch-npu)
    mkdir -p local
    root=https://raw.githubusercontent.com/airockchip/rknn-toolkit2/2c723177a94fac65cbc036d722907ddbc91980cf/rknpu2/runtime/Linux/librknn_api
    curl -fsSL --retry 3 "$root/include/rknn_api.h" -o local/rknn_api.h
    curl -fsSL --retry 3 "$root/aarch64/librknnrt.so" -o local/librknnrt.so
    echo '2d4160cd868efd7b83a72587e411c16d6972da5876e067bd73665cea778ce666  local/rknn_api.h' | sha256sum -c -
    echo '4b6cc575bedf8952b13db4b1190fa3b3d2ac213f00be774ff6ccd19d651970c0  local/librknnrt.so' | sha256sum -c -
    exit 0
    ;;
  build-npu)
    exec docker build --network none -f tools/docker/Dockerfile.npu -t autorace-robot:npu .
    ;;
  fetch-track)
    mkdir -p local
    file=local/vision_msgs-4.2.0.tar.gz
    curl -fsSL --retry 3 https://codeload.github.com/ros-perception/vision_msgs/tar.gz/286066f17659d70dd8181ad3ac7cd725f0e33551 -o "$file.part"
    echo "f350a1e83ddbabbebbb77be437ac26f85318113508d9bb588244f9917198ba3f  $file.part" | sha256sum -c -
    exec mv "$file.part" "$file"
    ;;
  build-track)
    exec docker build --network none --build-arg "ROBOT_BASE=$image" \
      -f tools/docker/Dockerfile.track -t autorace-robot:lap .
    ;;
  lidar-check)
    dev=/dev/ttyS0
    [[ -c $dev && $(stat -Lc '%t:%T' "$dev") == 4:40 ]] || exit 1
    command -v fuser >/dev/null || exit 1
    if fuser -s "$dev" || docker container inspect autorace-bench >/dev/null 2>&1; then
      echo 'Остановите стенд и освободите UART лидара.' >&2
      exit 1
    fi
    mkdir -p local
    capture=$(mktemp --suffix=.npz "$repo/local/c1-XXXXXXXX")
    echo "Запись: $capture"
    exec docker run --init --rm --name autorace-preview --network none --pull never \
      --cap-drop ALL --security-opt no-new-privileges -e ROS_DOMAIN_ID \
      --device "$dev:$dev:rw" --group-add "$(stat -Lc %g "$dev")" \
      -v "$repo/tools/robot/lidar_check.py:/check.py:ro" \
      -v "$capture:/capture.npz:rw" \
      "${ROBOT_IMAGE:-autorace-robot:lap}" python3 -Bu /check.py /capture.npz
    ;;
  fetch)
    mkdir -p local/robot-sources
    cd local/robot-sources
    exec bash "$repo/tools/docker/robot-deps.sh" fetch
    ;;
  build)
    if [[ -z ${UBUNTU_MIRROR+x} && -f local/ubuntu-mirror ]]; then
      export UBUNTU_MIRROR
      UBUNTU_MIRROR=$(<local/ubuntu-mirror)
    fi
    build_args=(--build-arg UBUNTU_MIRROR)
    if [[ -d local/robot-sources ]]; then
      build_args+=(--build-context robot_sources=local/robot-sources)
    fi
    exec docker build "${build_args[@]}" -f tools/docker/Dockerfile.robot -t "$image" .
    ;;
  check)
    exec docker exec -i autorace-preview robot-entrypoint python3 - "${2:-5}" < tools/robot/check.py
    ;;
  probe|start|status|measure|stop|shutdown|check-floor|test-forward|test-wheels|test-short|test-meter|test-resume|test-left|test-right|test-corner|test-start|test-track)
    exec bash tools/robot/bench.sh "$image" "$@"
    ;;
  preview|camera|offline|track-preview|npu-preview) ;;
  *)
    echo "Usage: bash tools/robot/robot.sh {prepare-race|diagnose-start|race|fetch|build|fetch-track|build-track|track-preview|lidar-check|fetch-npu|build-npu|npu-preview|offline|camera|preview|check|probe|start|status|measure|stop|shutdown|check-floor|test-forward|test-wheels|test-short|test-meter|test-resume|test-left|test-right|test-corner|test-start|test-track}" >&2
    exit 2
    ;;
esac

# A single 640x480 BGR frame (921600 bytes) exceeds the default DDS segment.
# Restrict this transport to the isolated container, including docker exec.
flags=(--rm --init --pull never --name autorace-preview --network none --shm-size 256m
  -e 'FASTDDS_BUILTIN_TRANSPORTS=SHM?sockets_size=8MB'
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
  if docker container inspect autorace-bench >/dev/null 2>&1; then
    echo 'Завершите стенд autorace-bench перед запуском просмотра.' >&2
    exit 1
  fi
  video=${VIDEO_DEVICE:-/dev/video0}
  device "$video" /dev/video0
  # V4L2 video capture devices have major 81 (hex 51).
  [[ $(stat -Lc %t "$video") == 51 ]] || { echo "Invalid video device: $video" >&2; exit 1; }
fi
if [[ $mode == track-preview ]]; then
  image=${ROBOT_IMAGE:-autorace-robot:lap}
  flags+=(-e ROBOCAR_DETECTOR=opencv)
  args+=(detector:=true)
elif [[ $mode == npu-preview ]]; then
  image=autorace-robot:npu
  flags+=(-e ROBOCAR_DETECTOR=hybrid)
  args+=(detector:=true backend:=hybrid)
  npu=${NPU_DEVICE:-/dev/dri/renderD129}
  [[ $npu =~ ^/dev/dri/renderD[0-9]+$ && ! -L $npu ]] || exit 1
  [[ $(basename "$(readlink -f "/sys/class/drm/${npu##*/}/device/driver")") == *rknpu* ]] ||
    { echo 'Задайте NPU_DEVICE для драйвера rknpu' >&2; exit 1; }
  device "$npu" "$npu"
fi
if [[ $mode == preview || $mode == track-preview || $mode == npu-preview ]]; then
  device /dev/ttyS0 /dev/ttyS0
  # Linux ttyS0 is major 4, minor 64. Reject an alias to another UART.
  [[ $(stat -Lc '%t:%T' /dev/ttyS0) == 4:40 ]] || { echo "Invalid lidar port" >&2; exit 1; }
else
  args+=(lidar:=false)
fi
if [[ -f local/camera.local.yaml ]]; then
  if [[ $mode != offline && -f local/focus.local.txt ]]; then
    focus=$(bash tools/robot/focus.sh "$video")
    flags+=(-e "ROBOCAR_CAMERA_FOCUS=$focus")
  fi
  flags+=(-v "$repo/local/camera.local.yaml:/camera.yaml:ro")
  args+=(camera_info_url:=file:///camera.yaml)
fi
if [[ -f local/lane.local.yaml ]]; then
  flags+=(-v "$repo/local/lane.local.yaml:/lane.yaml:ro")
  args+=(params_file:=/lane.yaml)
fi
exec docker run "${flags[@]}" "$image" "${args[@]}"
