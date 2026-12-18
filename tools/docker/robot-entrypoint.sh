#!/usr/bin/env bash
set -e
mkdir -p "$HOME"
source /opt/ros/lyrical/setup.bash
source /opt/ardu_ws/install/local_setup.bash
source /ws/install/local_setup.bash
if [[ ${1:-} == ros2 && ${2:-} == launch && ${3:-} == robocar_hardware && -c /dev/video0 ]]; then
  # The Lyrical v4l2_camera driver exposes size and format but no FPS parameter.
  v4l2-ctl -d /dev/video0 --set-fmt-video=width=640,height=480,pixelformat=YUYV --set-parm=15
fi
exec "$@"
