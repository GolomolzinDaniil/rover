#!/usr/bin/env bash
# Run on the operator's laptop. Authentication stays inside OpenSSH.
set -eo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")"
if [[ $# != 1 || ! $1 =~ ^[a-zA-Z0-9_][a-zA-Z0-9_.-]*@[a-zA-Z0-9][a-zA-Z0-9.-]*$ ]]; then
    echo "Использование: ./setup-robot.bash пользователь@адрес" >&2
    exit 2
fi
target=$1
local_tmp=$(mktemp -d)
socket="$local_tmp/ssh"
options=(-o ForwardAgent=no -o StrictHostKeyChecking=yes -o ConnectTimeout=10
         -o ServerAliveInterval=15 -o ServerAliveCountMax=4 -S "$socket")
cleanup() {
    ssh "${options[@]}" -O exit "$target" >/dev/null 2>&1 || :
    rmdir "$local_tmp" 2>/dev/null || :
}
trap cleanup EXIT
ssh "${options[@]}" -M -N -f "$target"
# Only transfer the controller, its tests and the installer. No .git or simulation.
remote_tmp=$(ssh "${options[@]}" "$target" 'mktemp -d /tmp/rover-XXXXXXXXXX')
[[ $remote_tmp =~ ^/tmp/rover-[a-zA-Z0-9]{10}$ ]] || exit 1
tar --exclude=__pycache__ --exclude=.pytest_cache --exclude='*.egg-info' \
    -czf - scripts/install-orangepi.bash src/rover_control |
    ssh "${options[@]}" "$target" "tar -xzf - -C '$remote_tmp'"
ssh "${options[@]}" -t "$target" \
    "cd '$remote_tmp' && bash scripts/install-orangepi.bash"
