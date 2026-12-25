#!/usr/bin/env bash
# Inventory only. No serial access, ROS publishers or control services.
set -eo pipefail
domain=${ROVER_REAL_DOMAIN_ID:-23}
[[ $domain =~ ^(0|[1-9][0-9]{0,2})$ && $domain -le 101 ]] || exit 2
if [[ $(uname -m) != aarch64 ]]; then
    exec ssh -S ~/.ssh/rover-%C -o BatchMode=yes -o ConnectTimeout=6 \
        orangepi@192.168.31.44 "ROVER_REAL_DOMAIN_ID=$domain bash -s" < "${BASH_SOURCE[0]}"
fi
cd ~/rover_docker
for port in /dev/ttyS3 /dev/ttyACM* /dev/ttyUSB*; do
    [[ -c $port ]] || continue
    ls -l "$port"
    fuser -v "$port" || :
done
[[ -c /dev/ttyS3 ]] || echo 'Нет UART3 для TELEM1'
[[ -f verified-XRCE-ttyS3 ]] || echo 'Связь XRCE на UART3 не подтверждена'
docker run -i --rm --cap-drop ALL --security-opt=no-new-privileges \
    --user "$(id -u):$(id -g)" --read-only --tmpfs /tmp:rw,nosuid,nodev \
    --network host -e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
    -e RMW_IMPLEMENTATION=rmw_fastrtps_cpp -e FASTDDS_BUILTIN_TRANSPORTS=UDPv4 \
    -e ROS_DOMAIN_ID="$domain" -e PYTHONDONTWRITEBYTECODE=1 \
    -v "$PWD/install:/ws/install:ro" rover:deps bash -ec '
source install/local_setup.bash >/dev/null
echo "ROS_DOMAIN_ID=$ROS_DOMAIN_ID"
exec python3 -' <<'PYTHON'
import time
import rclpy
from ardupilot_msgs.msg import Status
from rclpy.qos import qos_profile_sensor_data

rclpy.init()
node = rclpy.create_node("drive_observer", start_parameter_services=False, enable_rosout=False)
samples = []
node.create_subscription(Status, "/ap/status", samples.append, qos_profile_sensor_data)
end = time.monotonic() + 5
while time.monotonic() < end:
    rclpy.spin_once(node, timeout_sec=0.1)
for topic in ("/ap/status", "/ap/time", "/odom", "/cmd_vel", "/ap/cmd_vel"):
    print(topic, "publishers", [p.node_name for p in node.get_publishers_info_by_topic(topic)])
node.destroy_node()
rclpy.shutdown()
if not samples:
    raise SystemExit("Нет /ap/status за 5 с. Состояние привода неизвестно.")
print(samples[-1])
print("Safety и вращение колёс требуют отдельной проверки.")
if any(s.vehicle_type != Status.APM_ROVER or s.armed or s.failsafe for s in samples):
    raise SystemExit("Проверьте тип аппарата, Armed и failsafe.")
PYTHON
