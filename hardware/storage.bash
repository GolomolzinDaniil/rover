#!/usr/bin/env bash
# Read-only inventory before resuming builds. Works without the ROS image.
set -eo pipefail
if [[ $(uname -m) != aarch64 ]]; then
    exec ssh -S ~/.ssh/rover-%C -o ConnectTimeout=6 -o BatchMode=yes \
        orangepi@192.168.31.44 'bash -s' < "${BASH_SOURCE[0]}"
fi
date -u
uptime
findmnt -no SOURCE,FSTYPE,OPTIONS /
lsblk -o NAME,SIZE,TYPE,RO,MOUNTPOINT
df -h /
for path in /sys/class/nvme/nvme*/state /sys/fs/ext4/nvme*/errors_count; do
    if [[ -r $path ]]; then echo "$path $(cat "$path")"; fi
done
for boot in 0 -1; do
    journalctl -k -b "$boot" --no-pager 2>/dev/null |
        grep -iE 'nvme|pcie.*error|I/O error|ext4-fs (warning|error)|read-only|under.?voltage' |
        tail -30 || :
done
[[ -b /dev/nvme0n1p1 && $(findmnt -no OPTIONS /) == rw,* ]] || exit 1
sha256sum /boot/orangepiEnv.txt
