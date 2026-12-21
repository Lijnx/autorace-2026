FROM osrf/ros:lyrical-desktop-full
RUN apt-get update && apt-get install -y --no-install-recommends \
    python3-colcon-common-extensions \
    ros-lyrical-ros-gz \
    ros-lyrical-xacro \
    ros-lyrical-robot-state-publisher \
    ros-lyrical-rviz2 \
    ros-lyrical-teleop-twist-keyboard \
    && rm -rf /var/lib/apt/lists/*
WORKDIR /ws
ENTRYPOINT ["/bin/bash", "-lc"]
CMD ["exec bash"]
