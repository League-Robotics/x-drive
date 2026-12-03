#!/usr/bin/env python3
"""Visit each mark up close so pis/tools/survey_log.py (run beside it) gets good sightings.

    uv run --with numpy --with scipy --with pillow pis/tools/survey_pass.py MARKS.json [--only tag,dot]

MARKS.json from pis/tools/survey_fit.py: found marks with 'found_shop' and the map->shop fit. For
each mark, in order along the patio from where the robot is:
  tag: go to the nearest drivable spot 1.2 to 2.0 m from it, turn to face it, hold still 5 s;
  dot: go to 0.25 m short of it (the floor camera is 0.25 m ahead of the centre), face it, hold 4 s.
Moves use explore_map.py's planner on the live SLAM map and the drive node's `xd goto`.
Stops at 10.9 V. Prints one line per mark: reached or why not.
"""
import argparse, json, math, sys, time
from pathlib import Path

import numpy as np
from scipy import ndimage

sys.path.insert(0, str(Path(__file__).resolve().parent))
import explore_map as E      # noqa: E402

BASE = 'http://golem.home'


def battery():
    try:
        return E.get(BASE + '/drive/status.json')['battery_mv']
    except Exception:
        return 0


def face(pt, w=0.6):
    st = E.get(BASE + '/api/state'); p = st['pose_map']
    turn = math.degrees(math.remainder(math.atan2(pt[1] - p[1], pt[0] - p[0]) - p[2], 2 * math.pi))
    if abs(turn) > 4:
        return E.vmove(BASE, turn=turn).get('result')
    return 'reached'


def spot_near(target, rmin, rmax):
    """Nearest drivable cell (to the robot, by path) whose distance to target is in [rmin, rmax]."""
    w = E.World(BASE, set(), 0.02)
    r0, c0 = w.cell(*w.pose[:2])
    lab, _ = ndimage.label(w.ok)
    comp = lab == lab[r0, c0] if lab[r0, c0] else w.ok
    rr, cc = np.nonzero(comp)
    xy = np.array([w.xy(r, c) for r, c in zip(rr, cc)])
    d = np.hypot(xy[:, 0] - target[0], xy[:, 1] - target[1])
    ok = (d >= rmin) & (d <= rmax)
    if not ok.any():
        k = np.argmin(np.abs(d - rmin))
        return tuple(xy[k]), float(d[k])
    # prefer the middle of the band, then near the robot
    cand = xy[ok]; dd = d[ok]
    score = np.abs(dd - (rmin + rmax) / 2) + 0.15 * np.hypot(cand[:, 0] - w.pose[0], cand[:, 1] - w.pose[1])
    k = np.argmin(score)
    return tuple(cand[k]), float(dd[k])


def go(goal, note, tries=30):
    fails = 0
    for _ in range(tries):
        r = E.step_toward(BASE, goal, 0.02, 0.6, v=0.18, note=note)
        if r in ('there', 'blocked'):
            return r
        if r == 'failed':
            fails += 1
            if fails > 5:
                return 'failed'
            time.sleep(1.5)
    return 'far'


def main():
    ap = argparse.ArgumentParser(); ap.add_argument('marks'); ap.add_argument('--only', default='tag,dot')
    a = ap.parse_args()
    f = json.load(open(a.marks))
    R, t = np.array(f['map_to_shop']['R']), np.array(f['map_to_shop']['t'])
    to_map = lambda s: tuple(R.T @ (np.asarray(s, float) - t))
    want = a.only.split(',')
    marks = []
    for m in f['marks']:
        kind = 'dot' if 'dot' in m['mark'] else 'tag'
        if kind not in want or not m.get('found_shop') or 'not in the list' in m['mark'] or 'floor tag' in m['mark']:
            continue
        marks.append((m['mark'], kind, to_map(m['found_shop'])))
    # visit in a sweep: nearest first, then on along the patio
    p = E.get(BASE + '/api/state')['pose_map']
    order, cur = [], (p[0], p[1])
    while marks:
        k = min(range(len(marks)), key=lambda i: math.hypot(marks[i][2][0] - cur[0], marks[i][2][1] - cur[1]))
        order.append(marks.pop(k)); cur = order[-1][2]
    for name, kind, pt in order:
        b = battery()
        if 0 < b < 10900:
            print('stop: battery %d mV' % b, flush=True); return
        if kind == 'tag':
            spot, d = spot_near(pt, 1.2, 2.0)
            r = go(spot, 'close look at ' + name)
            fr = face(pt)
            time.sleep(5)
            print('%-14s %s: stood %.1f m off, face %s' % (name, r, d, fr), flush=True)
        else:
            p = E.get(BASE + '/api/state')['pose_map']
            v = np.array(pt) - np.array(p[:2]); v /= max(np.linalg.norm(v), 1e-6)
            spot = tuple(np.array(pt) - 0.25 * v)
            r = go(spot, 'over ' + name)
            fr = face(pt); time.sleep(4)
            print('%-14s %s, face %s' % (name, r, fr), flush=True)
    print('pass done; battery %d mV' % battery(), flush=True)


if __name__ == '__main__':
    main()
