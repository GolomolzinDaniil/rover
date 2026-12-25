#!/usr/bin/env bash
# Inspect serial mappings and ownership without opening any device.
set -eu
if [[ $(uname -m) != aarch64 ]]; then
    exec ssh -S ~/.ssh/rover-%C -o BatchMode=yes -o ConnectTimeout=6 \
        orangepi@192.168.31.44 'bash -s' < "${BASH_SOURCE[0]}"
fi
cat /proc/sys/kernel/random/boot_id
grep '^overlays=' /boot/orangepiEnv.txt || echo 'Нет overlays в orangepiEnv.txt'
id
failed=0
for n in 3 0; do
    tty=ttyS$n
    dt=/proc/device-tree
    node=$(tr -d '\0' < "$dt/aliases/serial$n")
    status=$(tr -d '\0' < "$dt$node/status")
    echo "$tty $node $status"
    group=uart3m0-xfer
    [[ $n == 0 ]] && group=uart0m2-xfer
    if cmp -s "$dt$node/pinctrl-0" "$dt/pinctrl/uart$n/$group/phandle"; then
        echo "$group OK"
    else
        echo "$tty: не подтверждена группа $group"
        failed=1
    fi
    if [[ $status != okay || ! -c /dev/$tty ]]; then
        failed=1
        continue
    fi
    ls -l "/dev/$tty"
    [[ -r /dev/$tty && -w /dev/$tty ]] || failed=1
    [[ /sys/class/tty/$tty/device/of_node -ef "$dt$node" ]] || {
        echo "Не подтверждено соответствие $tty и $node"
        failed=1
    }
    if [[ -f /tmp/rover-$tty.lock ]] && ! flock -n "/tmp/rover-$tty.lock" true; then
        echo "Порт $tty зарезервирован процессом Rover"
        failed=1
    elif systemctl is-active --quiet "serial-getty@$tty.service" ||
       grep -Eq "(^| )console=$tty(,| |$)" /proc/cmdline ||
       fuser -v "/dev/$tty"; then
        echo "Порт $tty занят"
        failed=1
    fi
done
echo 'Тип подключённых устройств и проводку проверяют отдельно.'
exit "$failed"
