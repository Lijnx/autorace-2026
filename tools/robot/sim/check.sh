#!/usr/bin/env bash
# Offline integration: build AP messages against the simulator's ROS libraries.
set -eo pipefail
cd "$(dirname "$0")/../../.."
image=${ROS_IMAGE:-osrf/ros@sha256:e6b1cb530b65588279681db53784e264ce5cf83f2cc33e689d27d6024d7f3ebe}
for file in runtime.zip ardupilot.tar; do
  [[ -f local/robot-sources/$file ]] || { echo 'Сначала bash tools/robot/robot.sh fetch'; exit 1; }
done
gpu=()
if [[ -n ${DISPLAY:-} && -c /dev/dxg && -d /dev/dri ]]; then
  gpu+=(--device /dev/dxg --device /dev/dri -v /usr/lib/wsl:/usr/lib/wsl:ro
        -v /tmp/.X11-unix:/tmp/.X11-unix:ro -e DISPLAY -e LD_LIBRARY_PATH=/usr/lib/wsl/lib
        -e GALLIUM_DRIVER=d3d12 -e MESA_D3D12_DEFAULT_ADAPTER_NAME="${MESA_D3D12_DEFAULT_ADAPTER_NAME:-NVIDIA}")
fi
docker run --rm --pull never --init --network none --shm-size 1g "${gpu[@]}" \
  -e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST -e GZ_IP=127.0.0.1 -e OPENBLAS_NUM_THREADS=1 \
  -e FASTDDS_DEFAULT_PROFILES_FILE=/tools/docker/fastdds.xml \
  -v "$PWD/local/robot-sources:/deps:ro" -v "$PWD/src:/source:ro" -v "$PWD/tools:/tools:ro" -w /ws \
  "$image" bash -ec '
    cd /deps
    echo "ca82461a0668fb0acb45cd47d099d809591776ff52fcfa65b44c6a5023c214ad  ardupilot.tar
bb7a38f9992c7f70a321cc38b2c8baa0bca9e5469823ee7e893dad3df4836ad9  runtime.zip" | sha256sum -c -
    cd /ws
    mkdir src
    tar xf /deps/ardupilot.tar -C src --strip-components=2 Tools/ros2/ardupilot_msgs
    python3 -m zipfile -e /deps/runtime.zip src
    cp -r /source/{robocar_lane,robocar_hardware,lane_vision,lidar_perception,mission_handlers,motion_control,object_detection} src/
    rm src/robocar_hardware/COLCON_IGNORE
    colcon build --symlink-install --base-paths src /source/simulation --packages-up-to robocar_hardware
    source install/setup.bash
    for scenario in "${@:-meter}"; do
      case "$scenario" in
        meter|short|resume|left|right|corner|obstacle|stale_scan|stale_camera|stale_odom|invalid_front_range) ;;
        *) exit 2 ;;
      esac
      export GZ_PARTITION="meter_${scenario}_$RANDOM"
      args="-r -s autorace_2026.sdf"
      if [[ -z ${DISPLAY:-} ]]; then args="-r -s --headless-rendering autorace_2026.sdf"; fi
      echo "Gazebo scenario: $scenario"
      setsid env --default-signal=INT ros2 launch robot_bringup autorace_2026.launch.py \
        rviz:=false gz_args:="$args" > sim.log 2>&1 &
      sim=$!
      # Start the straight floor trial 10 cm to the right of the race start.
      # At the race start the traffic light grazes the 60 cm safety sector.
      timeout 60 gz topic -e -n 1 -t /model/robocar/odometry >/dev/null ||
        { echo "No model odometry"; tail -20 sim.log; exit 1; }
      gz service -s /world/autorace_2026/set_pose/blocking --timeout 10000 \
        --reqtype gz.msgs.Pose --reptype gz.msgs.Boolean \
        --req "name:\"robocar\",position:{x:-1.42,y:-1.84,z:0.00005},orientation:{w:1}" |
        grep -q "data: true"
      setsid gz topic --json-output -e -t /world/autorace_2026/dynamic_pose/info > poses.jsonl &
      recorder=$!
      rc=0
      if [[ $scenario == left || $scenario == right || $scenario == corner ]]; then
        # Fixed reference panels outside the manoeuvre for 360-degree scans.
        for target in "rear -3.42 -1.84 0" "north -1.42 0.16 1.57" "south -1.42 -3.84 1.57"; do
          read -r name x y yaw <<< "$target"
          timeout 30 ros2 run ros_gz_sim create -world autorace_2026 -name "panel_$name" \
            -file /tools/robot/sim/target.sdf -x "$x" -y "$y" -z 0.20 -Y "$yaw"
        done
      fi
      # A stationary reference surface like the far wall of the test area.
      if [[ $scenario != invalid_front_range ]]; then
        x=0.58
        if [[ $scenario == obstacle ]]; then x=-0.85; fi
        timeout 30 ros2 run ros_gz_sim create -world autorace_2026 \
          -file /tools/robot/sim/target.sdf -x "$x" -y -1.84 -z 0.20
      fi
      timeout 300 python3 -u /tools/robot/sim/gazebo.py "$scenario" || rc=$?
      kill -TERM -- "-$recorder" || true
      wait "$recorder" || true
      kill -INT "$sim" || true
      wait "$sim" || true
      # Some versions leave the gz server running after the Ruby launcher exits.
      kill -TERM -- "-$sim" 2>/dev/null || true
      grep GL_RENDERER "$HOME/.gz/rendering/ogre2.log" | head -1 || true
      if ((rc)); then grep -E "ERROR|Segmentation|Exception" sim.log | head -6; exit "$rc"; fi
      python3 /tools/robot/sim/distance.py "$scenario" < poses.jsonl
    done
  ' sim "$@"
