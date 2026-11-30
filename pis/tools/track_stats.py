#!/usr/bin/env python3
"""Tracking quality from xdrive_base's tick log (--log CSV), one line per
motion (a stretch where the reference was moving): how far the robot was
from the reference, across and along the path, and how long it took to settle.
  ./pis/thor.sh 'tail -3000 /var/tmp/xdrive_base.csv' | python3 pis/tools/track_stats.py [SINCE_UNIX_TIME]
"""
import math
import sys

since = float(sys.argv[1]) if len(sys.argv) > 1 else 0.0
rows = []
for line in sys.stdin:
    p = line.strip().split(',')
    if len(p) < 29 or p[0] == 'wall':
        continue
    try:
        r = [float(p[0])] + [float(v) for v in p[2:]]
    except ValueError:
        continue
    if r[0] >= since:
        rows.append(r)
# r: 0 wall, 1 x, 2 y, 3 th, 4 vx, 5 vy, 6 wz, 7 rx, 8 ry, 9 rth, 10 spx, 11 spy, 12 spw
i = 0
while i < len(rows):
    if not any(abs(v) > 1e-4 for v in rows[i][10:13]):
        i += 1
        continue
    j = i
    while j < len(rows) and any(abs(v) > 1e-4 for v in rows[j][10:13]):
        j += 1
    k = min(len(rows), j + 50)                      # two seconds after the reference stops
    seg = rows[i:k]
    d = math.hypot(rows[j - 1][7] - rows[i][7], rows[j - 1][8] - rows[i][8])
    turn = math.degrees(rows[j - 1][9] - rows[i][9])
    along, across, yaw = [], [], []
    for r in seg:
        ex, ey = r[7] - r[1], r[8] - r[2]
        sp = math.hypot(r[10], r[11])
        if sp > 1e-3:                               # direction of travel in odom
            a = math.atan2(r[11], r[10]) + r[9]
            along.append(ex * math.cos(a) + ey * math.sin(a))
            across.append(-ex * math.sin(a) + ey * math.cos(a))
        else:
            along.append(math.hypot(ex, ey)); across.append(0.0)
        yaw.append(math.degrees(r[9] - r[3]))
    settle = next((n for n in range(len(seg) - 1, -1, -1)
                   if math.hypot(seg[n][7] - seg[n][1], seg[n][8] - seg[n][2]) > 0.005
                   or abs(math.degrees(seg[n][9] - seg[n][3])) > 0.7), 0)
    vmax = max(math.hypot(r[4], r[5]) for r in seg)
    spmax = max(math.hypot(r[10], r[11]) for r in seg)
    print(f'move {d * 1000:4.0f} mm, turn {turn:+5.0f} deg, {rows[j - 1][0] - rows[i][0]:4.1f} s: '
          f'behind max {max(along) * 1000:4.0f} mm, ahead max {-min(along) * 1000:4.0f} mm, '
          f'sideways max {max(abs(a) for a in across) * 1000:4.0f} mm, heading err max {max(abs(y) for y in yaw):4.1f} deg, '
          f'peak speed {vmax:.2f} of {spmax:.2f} m/s, settled {max(0.0, seg[settle][0] - rows[j - 1][0]):.1f} s after the reference stopped')
    i = k
