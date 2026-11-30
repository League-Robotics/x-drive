#!/usr/bin/env bash
# pis/tools/track_run.sh — drive the short tracking moves (30 cm forward and
# back twice, 15 cm left and right, 90 degrees each way) with the drive node as
# it is running, and print tracking and sample-by-sample wheel statistics.
# THE ROBOT MOVES: about 0.4 m of clear floor ahead and to the left.
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
OUT="${1:-/tmp/track.csv}"
"${HERE}/../thor.sh" "X=/opt/xdrive_base/xd; for g in '0.3 0 0' '-0.3 0 0' '0.3 0 0' '-0.3 0 0' '0 0.15 0' '0 -0.15 0' '0 0 90' '0 0 -90'; do \$X goto \$g --base --v ${V:-0.2} --w 1.0 | python3 -c \"import sys,json;d=json.loads(sys.stdin.read().strip().splitlines()[-1]);print('\$g ->',d['result'],d['secs'],'s',d.get('note',''))\"; sleep 1.5; done; cat /var/tmp/xdrive_base.csv" > "$OUT" 2>&1
grep -- "->" "$OUT" | tail -8
uv run -q --with numpy python - "$OUT" <<'PY'
import sys
import numpy as np
rows = [l.strip().split(',') for l in open(sys.argv[1]) if l.count(',') >= 28 and l[0].isdigit()]
st = np.array([r[1] for r in rows]); d = np.array([[float(x) for x in r[2:29]] for r in rows])
g = st == 'goal'
err = np.hypot(d[:, 6] - d[:, 0], d[:, 7] - d[:, 1])
print('tracking error while moving: mean %.1f mm, 95%% %.1f, max %.1f; heading max %.2f deg; tick mean %.0f ms max %.0f'
      % (err[g].mean() * 1000, np.percentile(err[g], 95) * 1000, err[g].max() * 1000,
         np.degrees(np.abs(d[g, 8] - d[g, 2])).max(), d[g, 26].mean(), d[g, 26].max()))
cmd, meas = d[:, 15:19], d[:, 19:23]
e = (meas - cmd)[g]
print('wheel speed, measured minus commanded, every sample (counts/s): mean %s  sd %s  worst %s'
      % (e.mean(0).round(0), e.std(0).round(0), np.abs(e).max(0).round(0)))
print('wheel peaks: measured %s, commanded %s' % (np.abs(meas[g]).max(0), np.abs(cmd[g]).max(0).round(0)))
rev = [(np.diff(np.sign(meas[g][:, c][np.abs(meas[g][:, c]) > 30])) != 0).sum() for c in range(4)]
print('wheel direction reversals during moves:', rev)
PY
