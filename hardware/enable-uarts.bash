#!/usr/bin/env bash
# Only for the inspected Orange Pi 5 boot image. Run interactively on the board.
set -euo pipefail
[[ $(hostname) == orangepi5 ]]
cd "$HOME/rover_docker/boot-backup"
file=/boot/orangepiEnv.txt
sha256sum -c <<'SUM'
95a02a8e475d1d507f404e3b226734de477cc2be10aeaec80499e41c8daf0a38  orangepiEnv.txt.orig
d32c02fb82327120b273f0ededdf7f3100b85894448f7ce1407441b1d0d2741a  orangepiEnv.txt.proposed
SUM
if cmp -s "$file" orangepiEnv.txt.proposed; then
    echo 'Оба UART уже указаны в загрузочном файле. Повторная запись и перезагрузка пропущены.'
    echo 'Проверьте работающую систему с ноутбука командой ./run.bash real-uart-check'
    exit 0
fi
if ! cmp -s "$file" orangepiEnv.txt.orig; then
    echo 'Загрузочный файл отличается от обеих проверенных версий. Запись и перезагрузка отменены.' >&2
    diff -u orangepiEnv.txt.orig "$file" || :
    exit 1
fi
[[ $(cat /sys/class/nvme/nvme0/state) == live ]]
[[ $(cat /sys/fs/ext4/nvme0n1p1/errors_count) == 0 ]]
[[ $(findmnt -no OPTIONS -T /boot) == rw,* ]]
fdtoverlay -i /boot/dtb/rockchip/rk3588s-orangepi-5.dtb -o /dev/null \
    /boot/dtb/rockchip/overlay/rk3588-uart{3-m0,0-m2}.dtbo
sudo install -m 0664 orangepiEnv.txt.proposed "$file.rover-new"
echo "d32c02fb82327120b273f0ededdf7f3100b85894448f7ce1407441b1d0d2741a  $file.rover-new" | sha256sum -c -
cmp "$file" orangepiEnv.txt.orig
sudo mv -T "$file.rover-new" "$file"
sync
cmp "$file" orangepiEnv.txt.proposed
sudo reboot
