#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
mkdir -p downloads src calibration bags
exec 9>.build.lock
flock -n 9 || exit 1
fetch() {
    if [[ ! -s downloads/$1 ]]; then
        curl -fLsS --retry 3 "$2" -o "downloads/$1.part"
        mv "downloads/$1.part" "downloads/$1"
    fi
}
for zip in robocar-ros2-quickstart-20261029.zip sllidar-ros2-lyrical-20261029.zip; do
    fetch "$zip" "https://ros.lms.ci.nsu.ru/robocar/modules/$zip"
done
sha256sum -c <<'SUM'
bb7a38f9992c7f70a321cc38b2c8baa0bca9e5469823ee7e893dad3df4836ad9  downloads/robocar-ros2-quickstart-20261029.zip
35fe30994a12fcd9bef676cd8d4f5dcf5a9eb7373849dc1ff734c029bb3f1153  downloads/sllidar-ros2-lyrical-20261029.zip
SUM
for zip in downloads/{robocar-ros2-quickstart,sllidar-ros2-lyrical}-20261029.zip; do
    unzip -qn "$zip" -d src
done
agent=8cf77415e64a9a95ace719f14a020b7a0745e19e
ap=fb773567896014da007bca58358704d4a0d8516f
fetch agent.tar.gz "https://codeload.github.com/micro-ROS/micro-ROS-Agent/tar.gz/$agent"
fetch ap.tar.gz "https://codeload.github.com/ArduPilot/ardupilot/tar.gz/$ap"
sha256sum -c <<'SUM'
a0b9aabfd20a1f55c711b00c14f447e9595f81ffe707f333d0bf561fd824ca4c  downloads/ap.tar.gz
1df843184380c22abca5081209061e287e9a9e6cbff27d996487e793ebd49e01  downloads/agent.tar.gz
SUM
tar -xzf downloads/agent.tar.gz -C src "micro-ROS-Agent-$agent"
tar -xzf downloads/ap.tar.gz -C src --strip-components=3 "ardupilot-$ap/Tools/ros2/ardupilot_msgs"
docker build --progress plain -f hardware/Dockerfile.lyrical -t rover:deps hardware
docker run --rm --cap-drop ALL --security-opt=no-new-privileges \
    --user "$(id -u):$(id -g)" -v "$PWD:/ws" -e CMAKE_BUILD_PARALLEL_LEVEL=3 \
    -e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST rover:deps bash -ec '
    colcon build --base-paths src --packages-skip micro_ros_agent --parallel-workers 2 --cmake-args -DCMAKE_BUILD_TYPE=Release
    source install/local_setup.bash
    python3 -c "import cv2, cv_bridge, rclpy, robocar_runtime.runtime, ardupilot_msgs.msg, rover_control.drive_course"
    python3 -m pytest -q src/rover_control/test src/robocar_runtime/test
    colcon build --build-base build-agent --base-paths src --packages-select micro_ros_agent --cmake-args -DCMAKE_BUILD_TYPE=Release
    '
