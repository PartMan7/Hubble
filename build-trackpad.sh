#!/usr/bin/env bash
# Build the trackpad firmware with podman, and flash each board whose port is given.
# Usage: build-trackpad.sh [classic-esp32-port [s3-port]]   ("" skips a port)
set -euo pipefail

classic_port=${1:-}
s3_port=${2:-}

# The serial ports need the dialout group, which the login session may not have picked up.
if [ -n "$classic_port$s3_port" ] && ! id -nG | grep -qw dialout; then
    exec sg dialout -c "$(printf '%q ' "$0" "$@")"
fi

root=$(git rev-parse --show-toplevel)

container() {
    podman run -i --rm --userns=keep-id --user "$(id -u):$(id -g)" --group-add keep-groups \
        --security-opt label=disable -e HOME=/tmp "$@"
}

# idf <host dir> <mount point> <command> [podman args...]
idf() {
    local dir=$1 mount=$2 cmd=$3
    shift 3
    container -v "$dir:$mount" -w "$mount" "$@" --entrypoint /bin/bash docker.io/espressif/idf:v5.5.6 \
        -c "source /opt/esp/idf/export.sh >/dev/null && $cmd"
}

# Classic ESP32. Mounted at /work because the existing build/ directory was configured with that path.
cmd="idf.py build"
device=()
if [ -n "$classic_port" ]; then
    cmd="idf.py -p $classic_port -b 115200 flash"
    device=(--device "$classic_port")
fi
idf "$root/local" /work "cd esp32-classic-hid-poc && $cmd" "${device[@]}"

# ESP32-S3
container -v "$root/work/HubBLE:/project" -w /project/webapp docker.io/library/node:22 \
    sh -c 'npm ci && npm run build'
cmd="tools/build-firmware.sh s3_zero"
device=()
if [ -n "$s3_port" ]; then
    cmd="$cmd && idf.py -C firmware -B firmware/build-s3_zero-trackpad -p $s3_port -b 115200 flash"
    device=(--device "$s3_port")
fi
idf "$root/work/HubBLE" /project "$cmd" -e HUBBLE_OVERLAY=trackpad "${device[@]}"
