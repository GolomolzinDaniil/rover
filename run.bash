#!/bin/bash

source /opt/ros/lyrical/setup.bash
colcon build --base-paths src \
    --packages-select robocar_description rover_interfaces rover_bringup rover_control \
    --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
source install/setup.bash
exec ros2 launch rover_bringup rover.launch.py "$@"
