#!/usr/bin/env bash
set -eo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")"

source /opt/ros/lyrical/setup.bash
# Keep simulator commands on this machine, separate from the physical car.
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export ROS_DOMAIN_ID="${ROVER_SIM_DOMAIN_ID:-73}"
export GZ_PARTITION="rover_driving_${UID}_${ROS_DOMAIN_ID}"

if [[ ${1:-} == light || ${1:-} == blocks || ${1:-} == parking || ${1:-} == gate ]]; then
    exec python3 src/rover_bringup/scripts/track_control.py "$@"
fi

colcon build --base-paths src --packages-up-to rover_bringup \
    --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
source install/local_setup.bash
exec ros2 launch rover_bringup rover.launch.py "$@"
