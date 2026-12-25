#!/usr/bin/env bash
set -eo pipefail
mode=$1
ip=${ROVER_IP:-192.168.31.44}
if [[ $# == 2 ]]; then ip=$2; elif [[ $# != 1 ]]; then exit 2; fi
[[ $ip =~ ^[A-Za-z0-9.-]+$ ]] || { echo 'Invalid robot IP/host' >&2; exit 2; }
target=orangepi@$ip
ssh_cmd=(ssh -S ~/.ssh/rover-%C -o ConnectTimeout=8)
domain=${ROVER_REAL_DOMAIN_ID:-23}
[[ $domain =~ ^(0|[1-9][0-9]{0,2})$ && $domain -le 101 && $domain != "${ROVER_SIM_DOMAIN_ID:-73}" ]] || exit 2
case $mode in
    real-build)
        tar --exclude=__pycache__ --exclude=.pytest_cache --exclude='*.egg-info' \
            -czf - hardware src/rover_control |
            "${ssh_cmd[@]}" "$target" 'set -e
                findmnt -nro OPTIONS -T "$HOME" | grep -Eq "(^|,)rw(,|$)"
                if dmesg | grep -Ei "EXT4-fs.*(error|read-only)|I/O error.*nvme|nvme.*(I/O error|timeout:|controller is down|resetting controller|CSTS=)|aborting journal"; then
                    echo "Сначала проверьте накопитель и питание" >&2
                    exit 1
                fi
                mkdir -p ~/rover_docker
                cd ~/rover_docker
                tar -xzf -
                bash hardware/build-lyrical.bash'
        exit ;;
    real-rviz)
        source /opt/ros/lyrical/setup.bash
        source install/local_setup.bash
        export ROS_DOMAIN_ID=$domain ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
        export ROS_STATIC_PEERS=$ip FASTDDS_BUILTIN_TRANSPORTS=UDPv4
        export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
        config=$(mktemp --suffix=.rviz)
        trap 'rm -f "$config"' EXIT
        sed 's|/color/image|/camera/image_raw|' src/rover_bringup/config/rover.rviz > "$config"
        rviz2 -d "$config"
        exit ;;
    real-wheel-check|real-wheel-test)
        exec .venv/bin/python hardware/wheel_usb.py "$mode" "$domain" "$ip" ;;
    real-motor-test|real-bench-check) ;;
    real)
        echo 'Тяга заблокирована до согласования стенда, Safety и проверки EKF.' >&2
        exit 1 ;;
    real-check|real-camera|real-lidar|real-sensors|real-dry-run|real-report|real-record|real-capture|real-agent|real-odom|real-view|real-params|real-imu) ;;
    *) echo "Unknown mode: $mode" >&2; exit 2 ;;
esac
tty=()
if [[ -t 0 && $mode != real-view ]]; then tty=(-t); fi
if [[ $mode == real-view ]]; then
    "${ssh_cmd[@]}" "$target" "cd ~/rover_docker && bash hardware/board.bash $mode $domain" |
        ffplay -loglevel warning -fflags nobuffer -flags low_delay -probesize 32 -f mjpeg -
else
    exec "${ssh_cmd[@]}" "${tty[@]}" "$target" "cd ~/rover_docker && bash hardware/board.bash $mode $domain"
fi
