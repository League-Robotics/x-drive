#!/usr/bin/env bash
# pis/wheel_test.sh — spin each hub motor port in turn (0,1,2,3, pause, again)
# at positive power, and say the port number on this Mac as each one starts.
# Stops thor's drive services for the test and starts them again after.
#   ./pis/wheel_test.sh [--power 12000] [--on 1.5] [--passes 2] [--ports 0,1,2,3] [--signs=1,-1,1,-1]
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
HOST="${WHEEL_TEST_HOST:-192.168.4.156}"   # thor
KEY="${HERE}/../../../home-projects/busboom-home-network/config/files/ansible"
SSH=(ssh -o BatchMode=yes -o ConnectTimeout=5 -o StrictHostKeyChecking=no -i "$KEY" "ansible@${HOST}")
restore() { "${SSH[@]}" 'sudo systemctl start revhub.service motion-control.service' || true; }
trap restore EXIT
"${SSH[@]}" 'sudo systemctl stop motion-control.service revhub.service'
"${SSH[@]}" "sudo -u ros python3 -u - $*" < "${HERE}/tools/wheel_test.py" | while read -r what n rest; do
  echo "$what ${n:-} ${rest:-}"
  case "$what" in
    PORT)  say -r 230 "$n" & ;;
    PAUSE) say -r 230 "pause" & ;;
    DONE)  say -r 230 "done" & ;;
  esac
done
wait
