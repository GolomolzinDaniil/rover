#!/usr/bin/env bash
# Enumerate USB serial descriptors only. Never open a serial device.
set -eu
shopt -s nullglob
ports=(/dev/ttyACM* /dev/ttyUSB*)
if (( ! ${#ports[@]} )); then
    echo 'Нет USB serial. Нужен кабель данных от USB Pixhawk к этому компьютеру.'
    exit 1
fi
for port in "${ports[@]}"; do
    ls -l "$port"
    udevadm info --query=property --name="$port" |
        grep -E '^(ID_VENDOR_ID|ID_MODEL_ID|ID_MODEL|ID_VENDOR|DEVLINKS)=' || :
    if [[ ! -r $port || ! -w $port ]]; then echo 'Нет прав на чтение/запись'; fi
    if fuser "$port" 2>/dev/null; then echo ' Порт уже открыт'; fi
done
