#!/usr/bin/env bash
# pis/tools/pidf_sweep.sh "P,I,D,F" ["P,I,D,F" ...] — for each setting: restart
# xdrive-base with it, TURN IN PLACE 0.5 rad/s for 3 s each way (the robot
# stays on its spot; 0.4 m clear all round), and print how the wheels followed
# their commands, sample by sample. Leaves /etc/default/xdrive-base empty and
# the node on its deployed setting at the end.
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"; T="${HERE}/../thor.sh"
OUT="$(mktemp -d)"
for pidf in "$@"; do
  "$T" "echo 'XDRIVE_BASE_ARGS=\"--wheel-pidf $pidf\"' | sudo tee /etc/default/xdrive-base >/dev/null; sudo systemctl restart xdrive-base; sleep 11; X=/opt/xdrive_base/xd; \$X vel 0 0 0.5 3 >/dev/null 2>&1; sleep 1.5; \$X vel 0 0 -0.5 3 >/dev/null 2>&1; sleep 1.5; cat /var/tmp/xdrive_base.csv" > "$OUT/run.csv" 2>&1
  uv run -q --with numpy python - "$OUT/run.csv" "$pidf" <<'PY'
import sys
import numpy as np
rows = [r for r in (l.strip().split(',') for l in open(sys.argv[1]) if l[:1].isdigit()) if len(r) >= 29]
st = np.array([r[1] for r in rows]); d = np.array([[float(x) for x in r[2:29]] for r in rows]); t = np.array([float(r[0]) for r in rows])
cmd, meas, wz, spw = d[:, 15:19], d[:, 19:23], d[:, 5], d[:, 11]
v = st == 'velocity'
segs = np.split(np.where(v)[0], np.where(np.diff(np.where(v)[0]) > 5)[0] + 1)
rise, ratio, sd, over = [], [], [], []
for s in segs:
    if len(s) < 30: continue
    tt = t[s] - t[s[0]]
    ok = np.where(np.abs(wz[s]) > 0.45)[0]                      # body turn rate reaches 90 % of 0.5
    rise.append(tt[ok[0]] if len(ok) else float('nan'))
    mid = s[(tt > 1.2) & (tt < 2.8)]
    ratio.append(np.abs(meas[mid]).mean() / np.abs(cmd[mid]).mean())
    sd.append((np.abs(meas[mid]) - np.abs(cmd[mid])).std())
    over.append(np.abs(wz[s]).max() / 0.5)
print('PIDF %-22s time to 90%% turn rate %.2f s | wheels run at %.0f%% of command | wheel scatter %3.0f counts/s | peak turn rate %.2fx'
      % (sys.argv[2], np.nanmean(rise), 100 * np.mean(ratio), np.mean(sd), np.max(over)), flush=True)
PY
done
"$T" "sudo truncate -s 0 /etc/default/xdrive-base; sudo systemctl restart xdrive-base"
