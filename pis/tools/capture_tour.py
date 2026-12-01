#!/usr/bin/env python3
"""Photograph the room for a textured 3D model: drive to stops spread over
the mapped floor (planned paths on the SLAM map), and at each one turn
through a full circle taking stills. Each still is taken twice, a moment
apart, so that anything that moved between the two can be masked out.

    uv run --with numpy --with scipy --with pillow pis/tools/capture_tour.py

Writes pis/slam/capture/NAME/ : NNNN_a.zip and NNNN_b.zip (colour, depth,
calibration, camera pose: see GET /api/keyframe.zip) and index.json. The
robot stands still for every still (no blur, and the pose and the picture
belong together).
"""
import argparse
import json
import math
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import explore_map as em
step_toward = em.step_toward

OUT = Path(__file__).resolve().parent.parent / 'slam' / 'capture'


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--base', default='http://192.168.4.100')
    ap.add_argument('--name', default=time.strftime('%Y%m%d_%H%M'))
    ap.add_argument('--spacing', type=float, default=0.65, help='stops this far apart, m')
    ap.add_argument('--views', type=int, default=8, help='stills per stop, evenly round the circle')
    ap.add_argument('--margin', type=float, default=0.02)
    ap.add_argument('--gap', type=float, default=0.6, help='seconds between the two shots of a still')
    ap.add_argument('--max-stops', type=int, default=60)
    ap.add_argument('--index-from', action='store_true', help='add to the stills already in this capture')
    a = ap.parse_args()
    out = OUT / a.name
    out.mkdir(parents=True, exist_ok=True)
    index = []

    # Stops along the middle of every aisle: drivable cells that are as far from things as any
    # neighbour (the ridge of the clearance map), connected to where the robot is, spaced out.
    import numpy as np
    from scipy import ndimage
    wd = em.World(a.base, set(), a.margin)
    lab, _ = ndimage.label(wd.ok)
    r0, c0 = wd.cell(wd.pose[0], wd.pose[1])
    reach = (lab == lab[r0, c0]) if lab[r0, c0] else wd.ok
    ridge = reach & (wd.dist >= ndimage.maximum_filter(wd.dist, size=5) - 1e-6)
    rr, cc = np.nonzero(ridge)
    pts = []
    for k in np.argsort(-wd.dist[rr, cc]):                       # widest places first, then fill in
        x, y = wd.xy(rr[k], cc[k])
        if all(math.hypot(x - p[0], y - p[1]) >= a.spacing for p in pts):
            pts.append((x, y))
    if a.index_from:
        index = json.loads((out / 'index.json').read_text())
        # Leave out stops near where stills were already taken (the robot's map pose is in each still).
        import zipfile
        been = []
        for e in index[::4]:
            try:
                been.append(json.loads(zipfile.ZipFile(out / f'{e["n"]:04d}_a.zip').read('meta.json'))['pose_map'][:2])
            except Exception:
                pass
        before = len(pts)
        pts = [p for p in pts if all(math.hypot(p[0] - b[0], p[1] - b[1]) > 0.55 for b in been)]
        print(f'{before - len(pts)} stops already photographed from; {len(pts)} new ones', flush=True)
    em.save_map(a.base, wd, 'capture_' + a.name)
    order, cur = [], (wd.pose[0], wd.pose[1])
    while pts:
        nxt = min(pts, key=lambda p: math.hypot(p[0] - cur[0], p[1] - cur[1]))
        pts.remove(nxt); order.append(nxt); cur = nxt
    order = order[:a.max_stops]
    print(f'{len(order)} stops, {a.views} stills each, into {out}', flush=True)

    def still(stop, view):
        time.sleep(0.9)                                   # let the robot and the exposure settle
        k = len(index)
        metas = []
        for tag in 'ab':
            try:
                z = em.get(a.base + '/api/keyframe.zip', binary=True, timeout=10)
            except OSError as exc:
                print('   no keyframe:', exc); return
            (out / f'{k:04d}_{tag}.zip').write_bytes(z)
            if tag == 'a':
                time.sleep(a.gap)
        index.append({'n': k, 'stop': stop, 'view': view, 't': time.time()})
        (out / 'index.json').write_text(json.dumps(index))

    for s, wp in enumerate(order):
        drive = em.get(a.base + '/drive/status.json')
        if drive['battery_mv'] < 10900:
            print(f"stop: battery {drive['battery_mv']} mV"); break
        res = 'moved'
        for _ in range(25):
            res = step_toward(a.base, wp, a.margin, 0.6, note=f'photo tour, stop {s + 1}/{len(order)}')
            if res != 'moved':
                break
        st = em.get(a.base + '/api/state')
        print(f'stop {s + 1}/{len(order)} ({res}) at map ({st["pose_map"][0]:+.2f}, {st["pose_map"][1]:+.2f}); '
              f'{len(index)} stills so far', flush=True)
        if res == 'blocked':
            continue                                      # could not plan a way there: skip it
        for v in range(a.views):
            still(s, v)
            r = em.xd(f'goto 0 0 {360.0 / a.views:.1f} --base --w 0.7 --timeout 20')
            if r.get('result') != 'reached':
                print(f'   turn did not finish: {r.get("result")} {r.get("note", "")}', flush=True)
                time.sleep(2)
    print(f'done: {len(index)} stills in {out}')


if __name__ == '__main__':
    main()
