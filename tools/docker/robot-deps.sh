#!/usr/bin/env bash
# Run inside Dockerfile.robot, from /opt/ardu_ws.
set -eo pipefail
source /opt/ros/lyrical/setup.bash

# Versions from https://ros.lms.ci.nsu.ru/robocar/index.html (Rover 4.7.2).
ap=fb773567896014da007bca58358704d4a0d8516f
agent=8cf77415e64a9a95ace719f14a020b7a0745e19e
modules=https://ros.lms.ci.nsu.ru/robocar/modules
mkdir -p src

download() {
  curl -fsSL --retry 3 "$1" -o "$2"
  echo "$3  $2" | sha256sum --check -
}

# Fetch only the messages from ArduPilot, without its toolchain and submodules.
git init -q ap
git -C ap remote add origin https://github.com/ArduPilot/ardupilot.git
git -C ap fetch --depth=1 --filter=blob:none --no-tags origin "$ap"
git -C ap checkout "$ap" -- Tools/ros2/ardupilot_msgs COPYING.txt
mv ap/Tools/ros2/ardupilot_msgs src/
install -Dm644 ap/COPYING.txt /usr/local/share/doc/ardupilot_msgs/COPYING.txt
rm -rf ap

download "https://codeload.github.com/micro-ROS/micro-ROS-Agent/tar.gz/$agent" agent.tar.gz \
  1df843184380c22abca5081209061e287e9a9e6cbff27d996487e793ebd49e01
tar -xzf agent.tar.gz -C src --strip-components=1 "micro-ROS-Agent-$agent/micro_ros_agent"
tar -xOf agent.tar.gz "micro-ROS-Agent-$agent/LICENSE" > src/micro_ros_agent/LICENSE
install -Dm644 src/micro_ros_agent/LICENSE /usr/local/share/doc/micro_ros_agent/LICENSE
download "$modules/robocar-ros2-quickstart-20261029.zip" runtime.zip \
  bb7a38f9992c7f70a321cc38b2c8baa0bca9e5469823ee7e893dad3df4836ad9
download "$modules/sllidar-ros2-lyrical-20261029.zip" lidar.zip \
  35fe30994a12fcd9bef676cd8d4f5dcf5a9eb7373849dc1ff734c029bb3f1153
unzip -q runtime.zip -d src
unzip -q lidar.zip -d src
install -Dm644 src/sllidar_ros2/LICENSE /usr/local/share/doc/sllidar_ros2/LICENSE
rm agent.tar.gz runtime.zip lidar.zip

# XRCE Agent 3.0.2 needs its own spdlog 1.9.2; Ubuntu's fmt rejects its log types.
# The older spdlog CMake project needs this compatibility level with CMake 4.
export CMAKE_BUILD_PARALLEL_LEVEL=3 MAKEFLAGS=-j3 CMAKE_POLICY_VERSION_MINIMUM=3.5
colcon build --executor sequential \
  --packages-select ardupilot_msgs micro_ros_agent robocar_description robocar_runtime sllidar_ros2 \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DCMAKE_CXX_STANDARD=17
rm -rf build log src
