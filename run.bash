#!/usr/bin/env bash
set -e

workspace_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
cd "$workspace_dir"


colcon build --base-paths src \
    --packages-select robocar_description rover_interfaces rover_bringup rover_control \
    --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3

source "$workspace_dir/install/setup.bash"

exec ros2 launch rover_bringup rover.launch.py "$@"
