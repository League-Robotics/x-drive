#!/usr/bin/env bash
# pis/deploy_base.sh — quick push of pis/xdrive_base to thor and restart of
# xdrive-base.service, for tuning. The Ansible role (playbooks/xdrive_base.yml)
# is the real install; this only replaces the three Python files.
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
tar -C "${HERE}/xdrive_base" -cf - base_node.py control.py otos.py xd.py xd | \
  "${HERE}/thor.sh" 'sudo tar -C /opt/xdrive_base -xf - --no-same-owner && sudo systemctl restart xdrive-base && sleep 7 && sudo journalctl -u xdrive-base -n 3 --no-pager | cut -c40-260'
