FROM --platform=linux/arm64 ros:humble-ros-base

ENV DEBIAN_FRONTEND=noninteractive

RUN apt-get update && apt-get install -y --no-install-recommends \
    python3-colcon-common-extensions \
    python3-opencv \
    python3-numpy \
    python3-pip \
    python3-yaml \
    ros-humble-cv-bridge \
    ros-humble-vision-msgs \
    && rm -rf /var/lib/apt/lists/*

RUN python3 -m pip install --no-cache-dir --no-deps rknn-toolkit-lite2==2.5.0

WORKDIR /ws

ENV OPENBLAS_NUM_THREADS=1

ENTRYPOINT ["/bin/bash", "-lc"]
CMD ["exec bash"]
