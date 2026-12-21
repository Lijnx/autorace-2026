#!/usr/bin/env bash
# Fetch on a connected host, or fetch and build in Dockerfile.robot.
set -eo pipefail

# Versions from https://ros.lms.ci.nsu.ru/robocar/index.html (Rover 4.7.2).
ap=fb773567896014da007bca58358704d4a0d8516f
agent=8cf77415e64a9a95ace719f14a020b7a0745e19e
xrce=a88c712b41a01e92583f4723f7f4f686863cf657  # v3.0.2
modules=https://ros.lms.ci.nsu.ru/robocar/modules

if [[ ${1:-} != fetch ]]; then
  source /opt/ros/lyrical/setup.bash
  mkdir -p src
  for file in ardupilot.tar agent.tar.gz xrce.tar.gz spdlog.tar.gz runtime.zip lidar.zip; do
    if [[ -f /archives/$file ]]; then cp "/archives/$file" .; fi
  done
fi

download() {
  if [[ ! -f $2 ]]; then
    curl -fsSL --retry 3 "$1" -o "$2.part"
    mv "$2.part" "$2"
  fi
  echo "$3  $2" | sha256sum --check -
}

# Fetch only the messages from ArduPilot, without its toolchain and submodules.
if [[ ! -f ardupilot.tar ]]; then
  tmp=$(mktemp -d)
  trap 'rm -rf "$tmp"' EXIT
  git init -q "$tmp"
  git -C "$tmp" remote add origin https://github.com/ArduPilot/ardupilot.git
  git -C "$tmp" fetch --depth=1 --filter=blob:none --no-tags origin "$ap"
  git -C "$tmp" checkout "$ap" -- Tools/ros2/ardupilot_msgs COPYING.txt
  # Avoid fetching unrelated blobs to resolve attributes in a partial clone.
  git -C "$tmp" archive --worktree-attributes --format=tar "$ap" \
    Tools/ros2/ardupilot_msgs COPYING.txt > ardupilot.tar.part
  mv ardupilot.tar.part ardupilot.tar
fi
echo 'ca82461a0668fb0acb45cd47d099d809591776ff52fcfa65b44c6a5023c214ad  ardupilot.tar' | sha256sum --check -

download "https://codeload.github.com/micro-ROS/micro-ROS-Agent/tar.gz/$agent" agent.tar.gz \
  1df843184380c22abca5081209061e287e9a9e6cbff27d996487e793ebd49e01
download "https://codeload.github.com/eProsima/Micro-XRCE-DDS-Agent/tar.gz/$xrce" xrce.tar.gz \
  c5060063cd7bb4885c3096a7367001c07b921e5a78776f340a4b20cb11ad61b3
download 'https://codeload.github.com/gabime/spdlog/tar.gz/refs/tags/v1.9.2' spdlog.tar.gz \
  6fff9215f5cb81760be4cc16d033526d1080427d236e86d70bb02994f85e3d38
download "$modules/robocar-ros2-quickstart-20261029.zip" runtime.zip \
  bb7a38f9992c7f70a321cc38b2c8baa0bca9e5469823ee7e893dad3df4836ad9
download "$modules/sllidar-ros2-lyrical-20261029.zip" lidar.zip \
  35fe30994a12fcd9bef676cd8d4f5dcf5a9eb7373849dc1ff734c029bb3f1153
if [[ ${1:-} == fetch ]]; then exit 0; fi

tar -xf ardupilot.tar -C src --strip-components=2 Tools/ros2/ardupilot_msgs
mkdir -p /usr/local/share/doc/{ardupilot_msgs,micro_ros_agent}
tar -xf ardupilot.tar -C /usr/local/share/doc/ardupilot_msgs COPYING.txt
tar -xzf agent.tar.gz -C src --strip-components=1 "micro-ROS-Agent-$agent/micro_ros_agent"
tar -xzf agent.tar.gz -C /usr/local/share/doc/micro_ros_agent --strip-components=1 \
  "micro-ROS-Agent-$agent/LICENSE" "micro-ROS-Agent-$agent/NOTICE"
mkdir -p /tmp/{xrce,spdlog}
tar -xzf xrce.tar.gz -C /tmp/xrce --strip-components=1
tar -xzf spdlog.tar.gz -C /tmp/spdlog --strip-components=1
install -Dm644 /tmp/spdlog/LICENSE /usr/local/share/doc/spdlog/LICENSE
# Keep the upstream superbuild, using verified sources for both ExternalProjects.
sed -i '/GIT_REPOSITORY/,+3c\            SOURCE_DIR /tmp/xrce' src/micro_ros_agent/cmake/SuperBuild.cmake
sed -i '/ExternalProject_Add(spdlog/,/PREFIX/ { /GIT_REPOSITORY/,+3c\            SOURCE_DIR /tmp/spdlog
}' /tmp/xrce/cmake/SuperBuild.cmake
unzip -q runtime.zip -d src
unzip -q lidar.zip -d src
install -Dm644 src/sllidar_ros2/LICENSE /usr/local/share/doc/sllidar_ros2/LICENSE
rm ardupilot.tar agent.tar.gz xrce.tar.gz spdlog.tar.gz runtime.zip lidar.zip

# XRCE Agent 3.0.2 needs its own spdlog 1.9.2; Ubuntu's fmt rejects its log types.
# The older spdlog CMake project needs this compatibility level with CMake 4.
export CMAKE_BUILD_PARALLEL_LEVEL=3 MAKEFLAGS=-j3 CMAKE_POLICY_VERSION_MINIMUM=3.5
colcon build --executor sequential \
  --packages-select ardupilot_msgs micro_ros_agent robocar_description robocar_runtime sllidar_ros2 \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DCMAKE_CXX_STANDARD=17
rm -rf build log src /tmp/xrce /tmp/spdlog
