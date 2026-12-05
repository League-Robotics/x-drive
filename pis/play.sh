#!/usr/bin/env bash
# pis/play.sh — run ansible-playbook for the robot's Pis with the secrets the
# garage roles need (ROBOT_GARAGE_WIFI_PASSWORD, ROS_PASSWORD) taken from the
# garage repo's .env. That file does not always parse as shell, so the values
# are read literally, not sourced.
#   ./pis/play.sh playbooks/site.yml --limit heimdall
# Before: in the garage repo, `dotconfig load main` and `dotconfig key load ansible`.
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
HOME_NET="${HOME_NETWORK_REPO:-$(cd "${HERE}/../../../home-projects/busboom-home-network" && pwd)}"
export HOME_NETWORK_REPO="$HOME_NET"   # repo_root in the inventory
for key in ROBOT_GARAGE_WIFI_PASSWORD ROS_PASSWORD; do
  [[ -n "${!key:-}" ]] && continue
  v="$(grep -E "^(export[[:space:]]+)?${key}=" "${HOME_NET}/.env" | tail -1 || true)"; v="${v#*=}"
  case "$v" in \'*\') v="${v:1:${#v}-2}" ;; \"*\") v="${v:1:${#v}-2}" ;; esac
  [[ -n "$v" ]] || { echo "ERROR: ${key} not in ${HOME_NET}/.env (dotconfig load main)." >&2; exit 1; }
  export "${key}=${v}"
done
# The voice agent's API key (role xdrive_voice), from this repo's .env; optional for other plays.
if [[ -z "${ANTHROPIC_API_KEY:-}" && -f "${HERE}/../.env" ]]; then
  v="$(grep -E '^(export[[:space:]]+)?ANTHROPIC_API_KEY=' "${HERE}/../.env" | tail -1 || true)"; v="${v#*=}"
  case "$v" in \'*\') v="${v:1:${#v}-2}" ;; \"*\") v="${v:1:${#v}-2}" ;; esac
  [[ -n "$v" ]] && export ANTHROPIC_API_KEY="$v"
fi
[[ -f "${HOME_NET}/config/files/ansible" ]] || { echo "ERROR: run 'dotconfig key load ansible' in ${HOME_NET}." >&2; exit 1; }
# The garage playbook runs `python3 collect_fleet_packages.py` on this machine
# and needs PyYAML; the Python that Ansible itself runs in (pipx venv) has it.
AP="$(command -v ansible-playbook)"; AP="$(readlink "$AP" || echo "$AP")"
[[ -x "$(dirname "$AP")/python3" ]] && export PATH="$(dirname "$AP"):$PATH"
cd "${HERE}/ansible"
exec ansible-playbook "$@"
