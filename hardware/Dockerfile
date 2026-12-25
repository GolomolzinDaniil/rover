FROM ros:lyrical-ros-base
SHELL ["/bin/bash", "-eo", "pipefail", "-c"]
RUN --mount=type=cache,target=/var/cache/apt,sharing=locked apt-get -o Acquire::Retries=3 update && DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends \
    build-essential git python3-colcon-common-extensions python3-pytest python3-opencv python3-yaml \
    ros-lyrical-{cv-bridge,xacro,robot-state-publisher,tf2-ros-py,tf2-tools,micro-ros-msgs,rosbag2} \
    && rm -rf /var/lib/apt/lists/*
WORKDIR /ws
ENV HOME=/tmp
USER 1000:1000
