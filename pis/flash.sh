#!/usr/bin/env bash
# pis/flash.sh — flash an SD card for one of the robot's Pis.
#
# A thin wrapper around the garage's scripts/flash-pi-card.sh (in the
# busboom-home-network repo), which does the download, the write and the
# cloud-init pre-seed (hostname, Robot_Garage Wi-Fi with a static address, the
# `ansible` account, the `jtl` admin). This wrapper only fills in the name, the
# Wi-Fi address and the Pi model from pis/ansible/inventory.
#
#   ./pis/flash.sh --detect                                   list cards, no writes
#   ./pis/flash.sh heimdall --render-only /tmp/heimdall-boot  preview cloud-init
#   ./pis/flash.sh heimdall -d /dev/diskN --confirm /dev/diskN
#
# Everything after the name goes straight to flash-pi-card.sh (-h there).
# HOME_NETWORK_REPO overrides where the garage repo is.
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
HOME_NET="${HOME_NETWORK_REPO:-$(cd "${HERE}/../../../home-projects/busboom-home-network" 2>/dev/null && pwd || true)}"
FLASH="${HOME_NET}/scripts/flash-pi-card.sh"
[[ -x "$FLASH" ]] || { echo "ERROR: ${FLASH:-flash-pi-card.sh} not found; set HOME_NETWORK_REPO." >&2; exit 1; }

if [[ "${1:-}" == "--detect" ]]; then exec "$FLASH" --detect; fi
NAME="${1:?usage: flash.sh <host> [flash-pi-card.sh options] | --detect}"; shift

VARS="$(cd "${HERE}/ansible" && ansible-inventory --host "$NAME" 2>/dev/null)" \
  || { echo "ERROR: '$NAME' is not in pis/ansible/inventory/hosts.ini." >&2; exit 1; }
IP="$(jq -r '.ansible_host // empty' <<<"$VARS")"
MODEL="$(jq -r '.pi_model // empty' <<<"$VARS")"
[[ -n "$IP" ]]    || { echo "ERROR: no ansible_host for $NAME." >&2; exit 1; }
[[ -n "$MODEL" ]] || { echo "ERROR: no pi_model in host_vars/${NAME}.yml." >&2; exit 1; }

# The garage script sources the garage .env for the Wi-Fi password and dies if
# that file does not parse as shell. Read the one value literally instead.
if [[ -z "${ROBOT_GARAGE_WIFI_PASSWORD:-}" && -f "${HOME_NET}/.env" ]]; then
  v="$(grep -E '^(export[[:space:]]+)?ROBOT_GARAGE_WIFI_PASSWORD=' "${HOME_NET}/.env" | tail -1 || true)"
  v="${v#*=}"
  case "$v" in \'*\') v="${v:1:${#v}-2}" ;; \"*\") v="${v:1:${#v}-2}" ;; esac
  [[ -n "$v" ]] && export ROBOT_GARAGE_WIFI_PASSWORD="$v"
fi

# The garage script only looks for ~/.ssh/id_{ed25519,rsa,ecdsa}.pub for the
# `jtl` admin account. When this Mac has none (keys held by Secretive), use
# the first one-line public key in ~/.ssh instead.
KEYARG=()
if [[ " $* " != *" --operator-key "* && " $* " != *" --no-operator "* ]] \
   && ! ls "$HOME"/.ssh/id_{ed25519,rsa,ecdsa}.pub >/dev/null 2>&1; then
  for k in "$HOME"/.ssh/*.pub; do
    [[ -f "$k" && "$(grep -c . "$k")" == 1 ]] && { KEYARG=( --operator-key "$k" ); break; }
  done
fi

# No terminal (an agent is running this): let sudo ask through a dialog.
if [[ ! -t 0 && -z "${SUDO_ASKPASS:-}" ]]; then export SUDO_ASKPASS="${HERE}/askpass.sh"; fi

exec "$FLASH" -n "$NAME" -i "$IP" --model "$MODEL" ${KEYARG[@]+"${KEYARG[@]}"} "$@"
