#!/usr/bin/env bash
# pis/spin_test.sh — rotate the robot in place and log OTOS, hub IMU and wheel
# encoders (pis/tools/spin_test.py; its arguments pass through). THE WHEELS RUN.
# Stops thor's drive services for the test and starts them again after.
#   ./pis/spin_test.sh out.csv [--seq 300:6,-300:6] [--scales 1,1,1,1]
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
OUT="$1"; shift
HOST="${SPIN_TEST_HOST:-192.168.4.156}"   # thor
KEY="${HERE}/../../../home-projects/busboom-home-network/config/files/ansible"
SSH=(ssh -o BatchMode=yes -o ConnectTimeout=5 -o StrictHostKeyChecking=no -i "$KEY" "ansible@${HOST}")
restore() { "${SSH[@]}" 'sudo systemctl start revhub.service motion-control.service' || true; }
trap restore EXIT
"${SSH[@]}" 'sudo systemctl stop motion-control.service revhub.service'
"${SSH[@]}" "sudo -u ros python3 -u - $*" < "${HERE}/tools/spin_test.py" > "$OUT"
