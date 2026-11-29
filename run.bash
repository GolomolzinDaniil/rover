#!/bin/bash

source /opt/ros/lyrical/setup.bash
colcon build \
    --packages-select robocar_description rover_bringup rover_control \
    --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
source install/setup.bash
ros2 launch rover_bringup rover.launch.py