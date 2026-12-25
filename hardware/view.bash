#!/usr/bin/env bash
set -eo pipefail
source /opt/ros/lyrical/setup.bash
export ROS_DOMAIN_ID=43 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
case ${1:-camera} in camera|scan) kind=${1:-camera} ;; *) exit 2 ;; esac
ssh -T -S ~/.ssh/rover-%C orangepi@192.168.31.44 \
  "docker exec rover-sensors bash -c 'source /opt/ros/lyrical/setup.bash && exec python3 hardware/view.py stream $kind'" |
  python3 "$(dirname "$0")/view.py" view "$kind"
