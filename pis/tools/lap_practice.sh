#!/usr/bin/env bash
# pis/tools/lap_practice.sh NAME VMAX [nav_run options] — one lap of the tour (stops 1 to 12 and
# back to 1) at a top speed, then its numbers (pis/tools/floor_map.py stats) appended to
# pis/scratch/data/laps.txt. Chart: pis/scratch/nav_NAME.png.
#   ./pis/tools/lap_practice.sh lap_020_off 0.20 --no-floor
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/../.."
name="$1"; vmax="$2"; shift 2
# Both sensors alive? After a restart the sensor API sometimes gets no camera frames (seen 2026-12-02:
# four laps capped at 0.15 m/s, 'one sensor only'); restarting it again cures that.
# Give a just-restarted API 40 s to come up before deciding (the first version of this check
# looked a second after a deploy's restart and 'cured' a fault that was not there).
for try in 1 2 3; do
  for w in $(seq 1 20); do
    curl -s -m 4 http://192.168.4.100/api/nav | grep -q '"depth": true' && break 2
    sleep 2
  done
  echo "depth camera not arriving in the navigator: restarting the sensor API (try $try)"
  ./pis/thor.sh -H 192.168.4.144 'sudo systemctl restart golem-sensor-api'; sleep 25
done
t0=$(date +%s)
uv run -q --with matplotlib pis/tools/nav_run.py "$name" --lap --vmax "$vmax" --secs 900 "$@" | grep -v turning | tail -4
T=(uv run -q --with numpy --with scipy --with matplotlib pis/tools/floor_map.py)
"${T[@]}" fetch "$name" >/dev/null
echo "vmax $vmax $* $("${T[@]}" stats "$name" --since "$t0" | tail -1)" | tee -a pis/scratch/data/laps.txt
