#!/usr/bin/env bash
set -eo pipefail
mode=$1
ip=${ROVER_IP:-192.168.31.44}
if [[ $# == 2 ]]; then ip=$2; elif [[ $# != 1 ]]; then exit 2; fi
[[ $ip =~ ^[A-Za-z0-9.-]+$ ]] || exit 2
case "$mode" in
    real|real-motor-test)
        echo 'Привод заблокирован. Нужны проверка Safety, стенда, EKF и отдельное согласование.' >&2
        exit 1 ;;
    real-check|real-camera|real-sensors|real-lidar|real-dry-run|real-report|real-record|real-agent) ;;
    *) exit 2 ;;
esac
if [[ $(uname -m) != aarch64 ]]; then
    tty=()
    if [[ -t 0 ]]; then tty=(-t); fi
    exec ssh "${tty[@]}" -S ~/.ssh/rover-%C "orangepi@$ip" "cd ~/rover-hw && bash hardware/run.bash $mode"
fi
export ROS_DOMAIN_ID=43
if [[ $mode == real-check ]]; then
    uname -a
    timedatectl show -p NTPSynchronized
    lsusb
    ls -l /dev/{video0,ttyS*,ttyACM*,ttyUSB*} 2>/dev/null || :
    docker ps --filter name=rover-sensors
fi
inside='source /opt/ros/lyrical/setup.bash && source /ws/install/local_setup.bash && exec "$@"'
interactive=()
if [[ -t 0 ]]; then interactive=(-it); fi
case $mode in
    real-report) exec docker exec rover-sensors bash -c "$inside" -- python3 hardware/report.py ;;
    real-record) exec docker exec "${interactive[@]}" rover-sensors bash -c "$inside" -- ros2 bag record -o "/logs/bench-$(date +%s)" --topics /camera/image_raw /camera/camera_info /tf /tf_static /scan /odom /imu /ap/imu/experimental/data /ap/time /ap/status /cmd_vel /ap/cmd_vel /rover/dry_run/cmd_vel /lane/status ;;
esac
opts=(--rm --init --network none --cap-drop ALL --security-opt no-new-privileges
      --read-only --tmpfs /tmp:rw,nosuid,nodev --shm-size 256m
      -e ROS_DOMAIN_ID -e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
      -e RMW_IMPLEMENTATION=rmw_fastrtps_cpp -e FASTDDS_DEFAULT_PROFILES_FILE=/ws/hardware/shm.xml
      -v "$PWD/install:/ws/install:ro" -v "$PWD/hardware:/ws/hardware:ro")
if [[ $mode == real-check ]]; then
    exec docker run "${opts[@]}" rover:lyrical bash -c "$inside" -- bash hardware/check.bash
fi
if docker ps --format '{{.Names}}' | grep -qx rover-physical-sensors; then
    echo "Датчики заняты другим профилем" >&2
    exit 1
fi
mkdir -p logs
opts+=(--name rover-sensors -v "$PWD/logs:/logs")
if [[ $mode != real-lidar ]]; then
    props=$(udevadm info -q property -n /dev/video0)
    grep -qx ID_VENDOR_ID=32e4 <<< "$props"
    grep -qx ID_MODEL_ID=0234 <<< "$props"
    if fuser /dev/video0; then echo "Камера занята" >&2; exit 1; fi
    exec 8> /tmp/rover-video0.lock
    flock -n 8 || exit 1
    opts+=(--device /dev/video0:rw --group-add "$(stat -c %g /dev/video0)")
fi
if [[ $mode != real-camera && -f verified-C1-ttyS0 ]]; then
    exec 7>/tmp/rover-ttyS0.lock
    flock -n 7 || exit 1
    [[ -c /dev/ttyS0 ]] && ! fuser /dev/ttyS0 || exit 1
    opts+=(--device /dev/ttyS0:rw --group-add "$(stat -c %g /dev/ttyS0)")
elif [[ $mode == real-lidar ]]; then
    echo 'Нет подтверждения C1 на UART0-M2' >&2
    exit 1
fi
exec docker run "${opts[@]}" rover:lyrical bash -c "$inside" -- ros2 launch rover_bringup real.launch.py mode:="${mode#real-}"
