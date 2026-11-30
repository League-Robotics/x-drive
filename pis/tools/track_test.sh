#!/usr/bin/env bash
# pis/tools/track_test.sh "ARGS" — restart xdrive-base on thor with extra
# arguments (kept in /etc/default/xdrive-base until changed), drive a fixed set
# of short moves (30 cm forward and back twice, 15 cm left and right, 90 degrees
# each way; about 0.3 m of clear floor needed ahead and to the left), and print
# tracking statistics. THE ROBOT MOVES. No obstacle guard is involved unless
# ARGS leaves it on and a lidar scan is arriving.
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
T="${HERE}/../thor.sh"; X=/opt/xdrive_base/xd
"$T" "echo 'XDRIVE_BASE_ARGS=\"$1\"' | sudo tee /etc/default/xdrive-base >/dev/null; sudo systemctl restart xdrive-base; sleep 8"
T0=$(date +%s)
"$T" "for g in '0.3 0 0' '-0.3 0 0' '0.3 0 0' '-0.3 0 0' '0 0.15 0' '0 -0.15 0' '0 0 90' '0 0 -90'; do $X goto \$g --base --v ${V:-0.2} --w 1.0 >/dev/null; sleep 1.5; done; tail -2500 /var/tmp/xdrive_base.csv; sudo vcgencmd get_throttled >&2" | python3 "${HERE}/track_stats.py" "$T0" | cut -c1-215
