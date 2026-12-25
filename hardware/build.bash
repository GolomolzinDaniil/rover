#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
exec 9>.build.lock
flock -n 9 || exit 1
[[ -b /dev/nvme0n1p1 && $(findmnt -no OPTIONS /) == rw,* ]] || exit 1
docker run --rm --cap-drop ALL --security-opt no-new-privileges \
    -v "$PWD:/ws" -w /ws -e CMAKE_BUILD_PARALLEL_LEVEL=2 -e MAKEFLAGS=-j2 \
    rover:lyrical bash -ec '
colcon build --parallel-workers 2 --base-paths vendor src --packages-skip micro_ros_agent --cmake-args -DBUILD_TESTING=OFF
source install/local_setup.bash
python3 -m pytest -q src/rover_control/test vendor/robocar_runtime/test
colcon build --base-paths vendor --packages-select micro_ros_agent --cmake-args -DBUILD_TESTING=OFF
'
