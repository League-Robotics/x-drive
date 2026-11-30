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
from goto_playfield import step_toward

OUT = Path(__file__).resolve().parent.parent / 'slam' / 'capture'


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--base', default='http://192.168.4.100')
    ap.add_argument('--name', default=time.strftime('%Y%m%d_%H%M'))
    ap.add_argument('--spacing', type=float, default=0.8, help='stops this far apart, m')
    ap.add_argument('--views', type=int, default=8, help='stills per stop, evenly round the circle')
    ap.add_argument('--margin', type=float, default=0.06)
    ap.add_argument('--gap', type=float, default=0.6, help='seconds between the two shots of a still')
    ap.add_argument('--max-stops', type=int, default=40)
    a = ap.parse_args()
    out = OUT / a.name
    out.mkdir(parents=True, exist_ok=True)
    index = []

    wd = em.World(a.base, set(), a.margin)
    n = max(1, int(a.spacing / wd.res))
    pts = [wd.xy(r, c) for r in range(n // 2, wd.h, n) for c in range(n // 2, wd.w, n) if wd.ok[r, c]]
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
