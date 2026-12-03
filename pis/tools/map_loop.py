#!/usr/bin/env python3
"""Keep mapping until the battery is done: explore, find a mark, spin, explore, next mark, spin...

    uv run --with numpy --with scipy --with pillow pis/tools/map_loop.py MARKS.json [--explore 6]

Run pis/tools/survey_log.py beside it (it records every mark seen while the robot holds still).
MARKS.json from pis/tools/survey_fit.py gives where the marks are on the SLAM map. Each round:
  1. up to --explore moves toward the nearest reachable unexplored edge (explore_map.py's planner);
  2. the nearest mark not visited in the last few rounds: a dot -> park the floor camera on it
     (0.25 m short of it, facing it); a tag -> stand 1.2 to 2 m from it, facing it;
  3. a full turn there in quarter turns (the lidar and cameras map all round; SLAM gets a known spot).
When nothing is left to explore it keeps cycling the marks. Stops only at 10.9 V, or after 25
moves in a row that did not finish. Saves the SLAM map every round (pis/slam/maps/NAME).
"""
import argparse, json, math, sys, time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import explore_map as E      # noqa: E402
from survey_pass import BASE, battery, face, spot_near, go      # noqa: E402


def explore_moves(n, dead, step_no):
    """Up to n moves toward frontiers. Returns how many moves were made."""
    made = 0
    for _ in range(n):
        try:
            w = E.World(BASE, set(), 0.02)
        except Exception as exc:
            print('  no map:', exc, flush=True); time.sleep(2); continue
        fr = [(s, xy) for s, xy in w.frontiers(int(0.35 / w.res))
              if all(math.hypot(xy[0] - d[0], xy[1] - d[1]) > 0.5 for d in dead)]
        best = None
        for size, xy in sorted(fr, key=lambda f: math.hypot(f[1][0] - w.pose[0], f[1][1] - w.pose[1]))[:10]:
            p = w.path(xy)
            if p and (best is None or p[1] - 0.02 * size < best[0]):
                best = (p[1] - 0.02 * size, xy)
            elif not p:
                dead.append(xy)
        if best is None:
            break
        r = E.step_toward(BASE, best[1], 0.02, 0.6, v=0.2, note='exploring')
        print('  explore toward (%+.2f, %+.2f): %s' % (best[1][0], best[1][1], r), flush=True)
        if r in ('blocked', 'there', 'failed'):
            dead.append(best[1])
        if r != 'failed':
            made += 1
    return made


def spin():
    for _ in range(4):
        E.vmove(BASE, turn=90)
        time.sleep(1.2)            # a still moment each quarter: the logger records only while still


def main():
    ap = argparse.ArgumentParser(); ap.add_argument('marks'); ap.add_argument('--explore', type=int, default=6)
    ap.add_argument('--name', default='yard_loop_' + time.strftime('%Y%m%d'))
    a = ap.parse_args()
    f = json.load(open(a.marks))
    R, t = np.array(f['map_to_shop']['R']), np.array(f['map_to_shop']['t'])
    marks = []
    for m in f['marks']:
        if m.get('found_shop') and 'not in the list' not in m['mark'] and 'floor tag' not in m['mark']:
            marks.append((m['mark'], 'dot' if 'dot' in m['mark'] else 'tag', tuple(R.T @ (np.asarray(m['found_shop'], float) - t))))
    last_visit = {m[0]: -99 for m in marks}
    dead, rnd = [], 0
    while True:
        b = battery()
        if 0 < b < 10900:
            print('stop: battery %d mV' % b, flush=True); break
        rnd += 1
        dead = dead[-40:]
        print('round %d, battery %d mV' % (rnd, b), flush=True)
        explore_moves(a.explore, dead, rnd)
        p = E.get(BASE + '/api/state')['pose_map']
        free = [m for m in marks if rnd - last_visit[m[0]] > 3] or marks
        name, kind, pt = min(free, key=lambda m: (last_visit[m[0]], math.hypot(m[2][0] - p[0], m[2][1] - p[1])))
        last_visit[name] = rnd
        if kind == 'dot':
            v = np.array(pt) - np.array(p[:2]); v /= max(np.linalg.norm(v), 1e-6)
            r = go(tuple(np.array(pt) - 0.25 * v), 'onto ' + name)
            fr = face(pt); time.sleep(1.5)
        else:
            spot, _ = spot_near(pt, 1.2, 2.0)
            r = go(spot, 'close look at ' + name)
            fr = face(pt); time.sleep(1.5)
        print('  %s: %s, face %s; spinning' % (name, r, fr), flush=True)
        spin()
        try:
            E.save_map(BASE, E.World(BASE, set(), 0.02), a.name)
        except Exception as exc:
            print('  map not saved:', exc, flush=True)
    print('done; battery %d mV' % battery(), flush=True)


if __name__ == '__main__':
    main()
