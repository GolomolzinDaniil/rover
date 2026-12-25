#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
export ROVER_MODE=$1 ROS_DOMAIN_ID=$2
name="rover-$1"
opts=(--rm --init --cap-drop ALL --security-opt=no-new-privileges --user "$(id -u):$(id -g)"
      --read-only --tmpfs /tmp:rw,nosuid,nodev
      --network host -e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
      -e RMW_IMPLEMENTATION=rmw_fastrtps_cpp -e FASTDDS_BUILTIN_TRANSPORTS=UDPv4
      -e ROS_DOMAIN_ID -e ROVER_MODE -e PYTHONDONTWRITEBYTECODE=1
      -v "$PWD/install:/ws/install:ro" -v "$PWD/hardware:/ws/hardware:ro"
      -v "$PWD/calibration:/ws/calibration:ro")
[[ -t 0 ]] && opts+=(-it)
if [[ $1 == real-check ]]; then
    findmnt -no SOURCE,FSTYPE,OPTIONS /
    df -h /
    dmesg | grep -Ei 'nvme|EXT4-fs.*error|I/O error|read-only' | tail -25 || :
fi
if [[ ,$(findmnt -nro OPTIONS -T "$PWD"), != *,rw,* ]]; then
    echo "Файловая система недоступна для записи. Проверьте NVMe." >&2
    exit 1
fi
# Local Fast DDS endpoints may select shared memory even with UDP discovery.
# Use the first long-lived ROS container as IPC owner. Stop it last.
owner=
for peer in rover-physical-sensors rover-real-imu rover-real-odom; do
    if [[ $(docker inspect -f '{{.State.Running}} {{.HostConfig.IpcMode}}' "$peer" 2>/dev/null) == 'true shareable' ]]; then
        owner=$peer
        break
    fi
done
if [[ -n $owner ]]; then
    opts+=(--ipc="container:$owner")
elif [[ $1 =~ ^real-(camera|sensors|lidar|imu|odom)$ ]]; then
    opts+=(--ipc=shareable --shm-size=256m)
fi
case "$1" in
    real-camera|real-sensors|real-lidar|real-check|real-report|real-odom) ;;
    real-agent|real-params|real-imu)
        # Fast DDS uses UDPv4. The XRCE bridge can run without camera or lidar.
        [[ -f verified-XRCE-ttyS3 ]] || { echo 'Нет подтверждения XRCE на ttyS3' >&2; exit 1; } ;;
    *)
        if ! docker inspect -f '{{.State.Running}}' rover-physical-sensors 2>/dev/null | grep -qx true; then
            echo 'Сначала запустите real-sensors' >&2
            exit 1
        fi ;;
esac
device() {
    [[ -c $1 && -r $1 && -w $1 ]] || { echo "Нет доступа к $1" >&2; exit 1; }
    case "$1" in
        /dev/video0) exec 8>/tmp/rover-video0.lock; flock -n 8 || exit 1 ;;
        /dev/ttyS0) exec 7>/tmp/rover-ttyS0.lock; flock -n 7 || exit 1 ;;
        /dev/ttyS3) exec 6>/tmp/rover-ttyS3.lock; flock -n 6 || exit 1 ;;
    esac
    if docker ps --format '{{.Names}}' | grep -qx rover-sensors; then
        echo "Изолированный профиль уже использует датчики" >&2
        exit 1
    fi
    if fuser "$1" 2>/dev/null; then echo "$1 занят" >&2; exit 1; fi
    opts+=(--device "$1:rw" --group-add "$(stat -c %g "$1")")
}
cmd=(ros2 launch /ws/hardware/real.launch.py)
case $1 in
    real-bench-check|real-motor-test|real-wheel-check|real-wheel-test)
        [[ -f verified-XRCE-ttyS3 && -f verified-EKF-origin && -f verified-C1-ttyS0 ]] || exit 1
        if docker ps --format '{{.Names}}' | grep -qx rover-real-odom; then
            echo 'Сначала остановите изолированный real-odom' >&2
            exit 1
        fi
        name=rover-bench
        cmd=(python3 -u hardware/bench_once.py "$1")
        if [[ $1 == real-wheel-* ]]; then
            [[ ${3:-} =~ ^[0-9a-f]{24}$ && -S hardware/.w-$3 ]] || exit 2
            cmd+=("$3")
        fi ;;
    real-camera|real-sensors|real-lidar)
        name=rover-physical-sensors
        if [[ $1 != real-lidar ]]; then
            props=$(udevadm info --query=property --name=/dev/video0)
            grep -qx ID_VENDOR_ID=32e4 <<< "$props"
            grep -qx ID_MODEL_ID=0234 <<< "$props"
            device /dev/video0
        fi
        if [[ $1 != real-camera ]]; then
            if [[ -f verified-C1-ttyS0 ]]; then
                device /dev/ttyS0
            elif [[ $1 == real-lidar ]]; then
                echo 'C1 на ttyS0 не подтверждён' >&2
                exit 1
            else
                echo 'Только камера. C1 на ttyS0 не подтверждён' >&2
            fi
        fi ;;
    real-agent)
        device /dev/ttyS3
        cmd=(ros2 run micro_ros_agent micro_ros_agent serial --dev /dev/ttyS3 -b 115200 -v 4) ;;
    real-params|real-imu)
        cmd=(python3 hardware/ap_observer.py "$1") ;;
    real-odom)
        [[ -f verified-EKF-origin ]] || { echo 'Сначала проверьте EKF и origin' >&2; exit 1; } ;;
    real-dry-run) ;;
    real-check)
        uname -mr
        timedatectl show -p NTPSynchronized
        lsusb
        ls -l /dev/{video0,ttyS*,ttyACM*,ttyUSB*} 2>/dev/null || :
        cmd=(bash -ec 'echo "$ROS_DISTRO $ROS_DOMAIN_ID $RMW_IMPLEMENTATION"
            python3 -c "import cv2, cv_bridge, rclpy, rover_control.drive_course, robocar_runtime.runtime, ardupilot_msgs.msg; print(cv2.__version__)"
            missing=0
            for pkg in v4l2_camera sllidar_ros2 robocar_runtime ardupilot_msgs micro_ros_agent rover_control robocar_description tf2_ros; do ros2 pkg prefix "$pkg" || missing=1; done
            ros2 topic list --no-daemon --spin-time 2 -t
            exit "$missing"') ;;
    real-record)
        mkdir -p bags
        opts+=(-v "$PWD/bags:/bags")
        cmd=(ros2 bag record -o "/bags/$(date +%Y%m%d-%H%M%S)" --topics
             /camera/image_raw /camera/camera_info /scan /odom /imu /tf /tf_static
             /ap/status /ap/time /ap/pose/filtered /ap/twist/filtered /ap/imu/experimental/data
             /cmd_vel /ap/cmd_vel /rover/dry_run/cmd_vel /lane/status) ;;
    real-report|real-view|real-capture)
        if [[ $1 == real-capture ]]; then
            mkdir -p calibration/frames
            opts+=(-v "$PWD/calibration/frames:/frames")
        fi
        cmd=(python3 hardware/observe.py "$1") ;;
    *) exit 2 ;;
esac
exec docker run "${opts[@]}" --name "$name" rover:deps bash -ec \
    'source install/local_setup.bash >/dev/null; exec "$@"' -- "${cmd[@]}"
