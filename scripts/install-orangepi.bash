#!/usr/bin/env bash
# Run by setup-robot.bash on the board. Does not start any hardware nodes.
set -eo pipefail
export PATH=/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin
payload=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
ws="$HOME/rover_course_ws"
fail() { echo "Остановка: $*" >&2; exit 1; }

echo '1/5  Проверка платы, ОС и накопителей'
source /etc/os-release
board=$(tr -d '\0' </proc/device-tree/model 2>/dev/null || true)
echo "$board | $PRETTY_NAME | $(uname -mr)"
findmnt -no SOURCE,FSTYPE,OPTIONS /
lsblk -o NAME,SIZE,MODEL,FSTYPE,MOUNTPOINTS
df -h / "$HOME"
[[ $board == *'Orange Pi 5'* && $(dpkg --print-architecture) == arm64 ]] ||
    fail 'Ожидается Orange Pi 5 arm64.'
[[ ${VERSION_CODENAME:-} == resolute || ${UBUNTU_CODENAME:-} == resolute ]] ||
    fail 'Для ROS 2 Lyrical требуется Ubuntu 26.04 (resolute).'
[[ $EUID != 0 ]] || fail 'Войдите как обычный пользователь с sudo.'
for path in / "$HOME"; do
    [[ ,$(findmnt -nro OPTIONS -T "$path"), == *,rw,* ]] || fail "$path доступен только для чтения."
done
sudo -v
kernel_log=$(sudo dmesg --color=never)
if grep -Ei '(EXT4-fs.*(shut down requested|error|remounting filesystem read-only)|I/O error.*nvme|nvme.*(controller is down|I/O error|timeout|device not ready|resetting controller)|aborting journal on device nvme)' <<< "$kernel_log"; then
    fail 'В текущей загрузке есть ошибки диска. Сначала проверьте питание и NVMe.'
fi
unset kernel_log
if [[ $(findmnt -no SOURCE /) == /dev/mmcblk* ]]; then
    echo 'Система запущена с карты или eMMC. Пакеты останутся в этой системе.'
fi
if [[ -e $ws && ! -f $ws/.rover-installer ]]; then
    fail "Каталог $ws уже занят. Его содержимое сохранено."
fi
mkdir -p "$ws/src" "$ws/downloads"
touch "$ws/.rover-installer"
cd "$ws"
exec > >(tee -a "$ws/setup.log") 2>&1
trap 'echo "Сбой на строке $LINENO. Журнал: $ws/setup.log" >&2' ERR

echo '2/5  ROS 2 Lyrical и зависимости'
export LANG=C.UTF-8 LC_ALL=C.UTF-8
apt_install() { sudo apt-get -o Acquire::Retries=3 install --no-remove -y "$@"; }
download() { curl --proto '=https' --proto-redir '=https' -fLsS --retry 3 -o "$2" "$1"; }
sudo apt-get -o Acquire::Retries=3 update
apt_install ca-certificates curl git unzip python3
if ! apt-cache show python3-opencv >/dev/null 2>&1; then
    apt_install software-properties-common
    sudo add-apt-repository -y universe
fi
if ! apt-cache show ros-lyrical-ros-base >/dev/null 2>&1; then
    base=https://github.com/ros-infrastructure/ros-apt-source/releases/download
    download https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest downloads/ros-source.json
    version=$(python3 -c 'import json; print(json.load(open("downloads/ros-source.json"))["tag_name"])')
    [[ $version =~ ^[0-9]+\.[0-9]+\.[0-9]+$ ]] || fail 'Не удалось определить версию ros2-apt-source.'
    download "$base/$version/ros2-apt-source_${version}.resolute_all.deb" downloads/ros2-apt-source.deb
    [[ $(dpkg-deb -f downloads/ros2-apt-source.deb Package) == ros2-apt-source ]] ||
        fail 'Неверный пакет ROS.'
    sudo dpkg -i downloads/ros2-apt-source.deb
    sudo apt-get -o Acquire::Retries=3 update
fi
apt_install build-essential cmake tmux v4l-utils nvme-cli python3-{opencv,numpy,yaml,pytest} \
    ros-dev-tools python3-colcon-common-extensions ros-lyrical-ros-base \
    ros-lyrical-{ament-cmake,ament-index-python,cv-bridge,geometry-msgs,nav-msgs,rclpy,rclcpp} \
    ros-lyrical-{sensor-msgs,std-msgs,std-srvs,launch,launch-ros,xacro,robot-state-publisher} \
    ros-lyrical-{tf2-ros,tf2-ros-py,tf2-tools,usb-cam}
source /opt/ros/lyrical/setup.bash

echo '3/5  Драйверы и исходники курса'
# Course versions from https://ros.lms.ci.nsu.ru/robocar/index.html
course_archive() {
    local file=$1
    shift
    local dest="downloads/$file" unpacked dir
    if [[ ! -f $dest ]]; then
        if [[ -f $HOME/$file ]]; then
            cp "$HOME/$file" "$dest.part"
        else
            download "https://ros.lms.ci.nsu.ru/robocar/modules/$file" "$dest.part"
        fi
        unzip -tq "$dest.part"
        mv "$dest.part" "$dest"
    fi
    unpacked=$(mktemp -d "$payload/unpack-XXXXXXXX")
    unzip -q "$dest" -d "$unpacked"
    for dir in "$@"; do
        [[ -f $unpacked/$dir/package.xml ]] || fail "В архиве $file нет пакета $dir."
        if [[ ! -e src/$dir ]]; then
            mv "$unpacked/$dir" src/
        fi
    done
}
pinned_source() {
    local dir=$1 repo=$2 revision=$3 checkout
    if [[ ! -e src/$dir ]]; then
        checkout=$(mktemp -d "$payload/git-XXXXXXXX")
        git -C "$checkout" init -q
        git -C "$checkout" fetch --no-tags --depth=1 "https://github.com/$repo.git" "$revision"
        git -C "$checkout" checkout --quiet --detach FETCH_HEAD
        mv "$checkout" "src/$dir"
    fi
    [[ $(git -C "src/$dir" rev-parse HEAD) == "$revision" ]] ||
        fail "Версия $dir отличается от версии курса. Локальные файлы сохранены."
}
course_archive robocar-ros2-quickstart-20261029.zip robocar_description robocar_runtime
course_archive sllidar-ros2-lyrical-20261029.zip sllidar_ros2
pinned_source ardupilot ArduPilot/ardupilot fb773567896014da007bca58358704d4a0d8516f
pinned_source micro_ros_agent micro-ROS/micro-ROS-Agent 8cf77415e64a9a95ace719f14a020b7a0745e19e
if [[ -e src/rover_control ]]; then
    mv src/rover_control "$(mktemp -d "$ws/previous-XXXXXXXX")/"
fi
cp -a "$payload/src/rover_control" src/
paths=(src/ardupilot/Tools/ros2/ardupilot_msgs src/micro_ros_agent
       src/robocar_description src/robocar_runtime src/sllidar_ros2 src/rover_control)
if [[ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]]; then
    sudo rosdep init
fi
rosdep update --rosdistro lyrical
rosdep install --rosdistro lyrical --from-paths "${paths[0]}" "${paths[1]}" \
    --ignore-src --skip-keys microxrcedds_agent -y

echo '4/5  Сборка пакетов и тестирование контроллера'
export CMAKE_BUILD_PARALLEL_LEVEL=2
colcon build --base-paths "${paths[@]}" --executor sequential --symlink-install \
    --packages-select ardupilot_msgs micro_ros_agent robocar_description robocar_runtime \
    sllidar_ros2 rover_control --cmake-args -DCMAKE_BUILD_TYPE=Release
cat > "$ws/env.bash" <<'ENV'
source /opt/ros/lyrical/setup.bash
source "$HOME/rover_course_ws/install/local_setup.bash"
export ROS_DOMAIN_ID="${ROVER_REAL_DOMAIN_ID:-23}"
ENV
source "$ws/env.bash"
for pkg in ardupilot_msgs micro_ros_agent robocar_description robocar_runtime sllidar_ros2 usb_cam rover_control; do
    ros2 pkg prefix "$pkg"
done
python3 -c 'from rover_control.drive_course import DriveCourse; print("Импорт DriveCourse OK")'
python3 -m pytest -q src/rover_control/test

echo '5/5  Права пользователя и наличие устройств'
for group in dialout video; do
    if ! id -nG "$USER" | tr ' ' '\n' | grep -qx "$group"; then
        sudo usermod -aG "$group" "$USER"
        echo "Добавлена группа $group. Для применения войдите по SSH заново."
    fi
done
for port in /dev/ttyS3 /dev/ttyS0; do
    if [[ -c $port ]]; then
        ls -l "$port"
    else
        echo "Не обнаружен $port. Проверьте UART в armbian-config."
    fi
done
if ! v4l2-ctl --list-devices; then
    echo 'Проверьте подключение USB-камеры и права группы video.'
fi
echo 'Пакеты установлены. Датчики и привод автоматически не запускались.'
echo 'Для каждой новой сессии: source ~/rover_course_ws/env.bash'
