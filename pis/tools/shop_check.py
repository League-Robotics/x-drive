#!/usr/bin/env python3
"""The shop map against Eric's marks: where the robot finds each mark inside, in the shop frame
(the lidar localiser's), against pis/slam/datums.md; and the correction that puts the map on them.

    uv run --with numpy --with opencv-python-headless pis/tools/shop_check.py LOG.jsonl[,LOG2...] [OUT_PREFIX]

LOG from pis/tools/survey_log.py with the shop pose known ('pose_shop'). Uses:
  upright 25h9 tags (forward camera; nearest sightings), any 36h11 floor tags in MARKS (floor camera),
  the chalk line (east-west zero, shop y = -0.765: floor-camera lines running along x within
  0.4 m of it, their mean y), and the ceiling tags (ceiling camera rays, mount from
  pis/slam/ceiling_tags.json; their own positions came from the robot, so they check the
  localiser's consistency, not Eric's tape).
Fit: rigid (turn + shift) from robot-found to measured over the tags and floor tag; the chalk
line is reported as its offset. Picture: the golden map (Eric's marks, rings), the shop's lidar
map underneath (http://golem.home/api/nav/base.png), found marks filled, south up.
"""
import json, math, sys, urllib.request
from pathlib import Path

import cv2, numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE)); sys.path.insert(0, str(HERE.parent / 'golem_web'))
from datums_map import MARKS, EW0, NS0          # noqa: E402
from survey_fit import rigid, ceiling_map, MEASURED_CEILING      # noqa: E402
from gridmap import X0, X1, Y0, Y1               # noqa: E402

MEAS = {}
for lab, x, y, kind, _ in MARKS:
    if kind == 'tag':
        MEAS[('tag', int(lab.split()[1]))] = (x, y)
    elif kind == 'floortag':
        MEAS[('floor', int(lab.split()[2]))] = (x, y)


def main():
    logs = sys.argv[1]
    out = sys.argv[2] if len(sys.argv) > 2 else str(HERE.parent / 'scratch' / 'explore' / 'shop_check')
    rec = [json.loads(l) for lg in logs.split(',') for l in open(lg) if l.strip()]
    found, chalk, ceil, lines_all = {}, [], {}, []
    for r in rec:
        if not r.get('pose_shop'):
            continue
        if r['kind'] == 'wall' and r.get('shop'):
            found.setdefault(('tag', r['id']), []).append((r['range_m'], r['shop']))
        elif r['kind'] == 'floor':
            for t in r['tags']:
                if t.get('shop') and t['family'] == '36h11':
                    found.setdefault(('floor', t['id']), []).append((0.3, t['shop']))
            for l in r['lines']:
                if l.get('shop'):
                    a, b = np.array(l['shop'])
                    lines_all.append((a, b))
                    d = b - a
                    if abs(d[0]) > 2 * abs(d[1]) and abs((a[1] + b[1]) / 2 - EW0) < 0.4:   # along x, near y=-0.765
                        chalk.append((a[1] + b[1]) / 2)
        elif r['kind'] == 'ceiling':
            for t in r['tags']:
                if t.get('ray'):
                    ceil.setdefault(t['id'], []).append(ceiling_map(r['pose_shop'], t['ray']))
    pos = {}
    for k, v in found.items():
        v.sort(key=lambda q: q[0])
        near = [p for rng, p in v if rng <= max(2.5, v[0][0] * 1.3)]
        pos[k] = (np.median(near, axis=0), len(v), v[0][0])
    pairs = [(pos[k][0], MEAS[k]) for k in MEAS if k in pos]
    R, t = (rigid([p[0] for p in pairs], [p[1] for p in pairs]) if len(pairs) >= 2 else (np.eye(2), np.zeros(2)))
    rot = math.degrees(math.atan2(R[1, 0], R[0, 0]))
    print('marks found: %d of %d measured; correction (found -> tape): turn %+.2f deg, shift (%+.3f, %+.3f) m'
          % (len(pairs), len(MEAS), rot, t[0], t[1]))
    rows = []
    for k in sorted(set(MEAS) | set(pos), key=str):
        m = MEAS.get(k); f = pos.get(k)
        row = {'mark': '%s %d' % ('tag' if k[0] == 'tag' else 'floor tag', k[1]), 'tape': m,
               'found': [round(float(v), 3) for v in f[0]] if f else None, 'n': f[1] if f else 0,
               'nearest_m': round(f[2], 2) if f else None}
        if m and f:
            row['off_m'] = round(float(np.linalg.norm(np.array(f[0]) - m)), 3)
            row['off_after_fit_m'] = round(float(np.linalg.norm(R @ f[0] + t - m)), 3)
        rows.append(row)
        print('%-12s tape %-18s found %-20s %s' % (row['mark'], m, row['found'],
              ('off %.3f m (after the fit %.3f m), %d sightings, nearest %.1f m' % (row['off_m'], row['off_after_fit_m'], row['n'], row['nearest_m'])) if 'off_m' in row else ''))
    if chalk:
        cy = float(np.median(chalk))
        print('chalk line: found at shop y = %.3f (tape/robot datum %.3f): off %+.3f m, %d line sightings' % (cy, EW0, cy - EW0, len(chalk)))
    for i, v in sorted(ceil.items()):
        p = np.median(v, axis=0); m = MEASURED_CEILING.get(i)
        print('ceiling %d: found (%.3f, %.3f)%s, %d sightings' % (i, p[0], p[1], (' vs surveyed (%.3f, %.3f): off %.3f m' % (m[0], m[1], math.hypot(p[0] - m[0], p[1] - m[1]))) if m else '', len(v)))

    # picture: lidar map under, golden marks as rings, found marks filled
    raw = urllib.request.urlopen('http://golem.home/api/nav/base.png', timeout=8).read()
    base = cv2.imdecode(np.frombuffer(raw, np.uint8), cv2.IMREAD_COLOR)
    bh, bw = base.shape[:2]; res = (X1 - X0) / bw
    PX = 70; x0, x1, y0, y1 = -4.5, 4.0, -2.5, 4.0
    H, W = int((x1 - x0) * PX), int((y1 - y0) * PX)
    # canvas (col=(y-y0)PX, row=(x-x0)PX) <- base pixel (c=(x-X0)/res, r=(Y1-y)/res)
    M = np.array([[0, 1 / (PX * res), (x0 - X0) / res], [-1 / (PX * res), 0, (Y1 - y0) / res]])
    img = cv2.warpAffine(base, M, (W, H), flags=cv2.INTER_LINEAR | cv2.WARP_INVERSE_MAP, borderValue=(110, 110, 110))
    img = cv2.addWeighted(img, 0.55, np.full_like(img, 255), 0.45, 0)
    cv = lambda x, y: (int(round((y - y0) * PX)), int(round((x - x0) * PX)))
    for g in range(int(np.ceil(x0)), int(x1) + 1):
        cv2.line(img, cv(g, y0), cv(g, y1), (215, 200, 185), 1)
    for g in range(int(np.ceil(y0)), int(y1) + 1):
        cv2.line(img, cv(x0, g), cv(x1, g), (215, 200, 185), 1)
    cv2.line(img, cv(x0, EW0), cv(x1, EW0), (0, 120, 240), 2)
    cv2.line(img, cv(NS0, y0), cv(NS0, y1), (0, 120, 240), 2)
    for a, b in lines_all:
        cv2.line(img, cv(*a), cv(*b), (255, 190, 0), 2)
    for row in rows:
        col = (150, 0, 150) if 'floor' in row['mark'] else (30, 30, 200)
        if row['tape']:
            cv2.circle(img, cv(*row['tape']), 10, col, 2)
        if row['found']:
            cv2.circle(img, cv(*row['found']), 6, col, -1)
            if row['tape']:
                cv2.line(img, cv(*row['tape']), cv(*row['found']), col, 1)
        p = cv(*(row['found'] or row['tape']))
        txt = row['mark'] + ('  %.2f m off' % row['off_m'] if 'off_m' in row else '')
        cv2.putText(img, txt, (p[0] + 12, p[1] - 6), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 3)
        cv2.putText(img, txt, (p[0] + 12, p[1] - 6), cv2.FONT_HERSHEY_SIMPLEX, 0.5, col, 1)
    for i, v in ceil.items():
        p = np.median(v, axis=0); m = MEASURED_CEILING.get(i)
        if m:
            cv2.circle(img, cv(*m), 9, (200, 0, 200), 2)
        cv2.circle(img, cv(*p), 5, (200, 0, 200), -1)
        cv2.putText(img, 'ceiling %d' % i, (cv(*p)[0] + 10, cv(*p)[1] + 14), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (200, 0, 200), 1)
    cx, cy_ = W - 60, 60
    cv2.arrowedLine(img, (cx, cy_ - 30), (cx, cy_ + 30), (40, 40, 220), 2, tipLength=0.25)
    cv2.putText(img, 'S', (cx - 5, cy_ - 36), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (40, 40, 40), 2)
    cv2.putText(img, 'N', (cx - 5, cy_ + 50), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (40, 40, 40), 2)
    cv2.putText(img, "shop lidar map; orange: zero lines; rings: Eric's tape; filled: found by the robot; cyan: floor lines seen. 1 m grid, south up, west right.",
                (10, H - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (40, 40, 40), 1)
    cv2.imwrite(out + '.png', img)
    json.dump({'correction': {'turn_deg': rot, 'shift': t.tolist(), 'R': R.tolist()}, 'marks': rows,
               'chalk_y': float(np.median(chalk)) if chalk else None}, open(out + '.json', 'w'), indent=1)
    print('picture', out + '.png')


if __name__ == '__main__':
    main()
