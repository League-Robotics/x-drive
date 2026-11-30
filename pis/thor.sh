#!/usr/bin/env bash
# pis/thor.sh — run a command on thor as the ansible user (garage key).
#   ./pis/thor.sh 'sudo journalctl -u xdrive-base -n 20 --no-pager'
#   ./pis/thor.sh -H 192.168.4.144 'uptime'       # another Pi
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
HOST=192.168.4.156
[[ "${1:-}" == "-H" ]] && { HOST="$2"; shift 2; }
exec ssh -o BatchMode=yes -o ConnectTimeout=8 -o StrictHostKeyChecking=no \
  -i "${HERE}/../../../home-projects/busboom-home-network/config/files/ansible" "ansible@${HOST}" "$@"
