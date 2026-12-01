#!/usr/bin/env python3
"""Fill the count grids: go to stations spread along the middle of every
aisle (planned on the SLAM map) and at each turn a full circle in steps,
standing still at every step so the lidar and the depth camera are counted
into the grids (the robot only counts while it is still). After every
station the grids are saved on the robot and copied off it (grid_sync.py).

    uv run --with numpy --with scipy --with pillow --with zarr pis/tools/grid_tour.py

Needs an anchor (grid_anchor.py) and a SLAM map to plan on (explore_map.py).
"""
import argparse
import math
import sys
import time
import urllib.request
from pathlib import Path

import numpy as np
from scipy import ndimage

sys.path.insert(0, str(Path(__file__).resolve().parent))
import explore_map as em
import grid_sync


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--base', default='http://192.168.4.100')
    ap.add_argument('--spacing', type=float, default=0.8, help='stations this far apart, m')
    ap.add_argument('--views', type=int, default=12, help='headings per station')
    ap.add_argument('--dwell', type=float, default=2.5, help='seconds standing still at each heading')
    ap.add_argument('--margin', type=float, default=0.02)
    ap.add_argument('--rounds', type=int, default=1, help='go round all the stations this many times')
    a = ap.parse_args()
    st = em.get(a.base + '/api/state')
    if not (st.get('grid') or {}).get('anchored'):
        sys.exit('no anchor: run grid_anchor.py under the floor camera first')

    for rnd in range(a.rounds):
        wd = em.World(a.base, set(), a.margin)
        lab, _ = ndimage.label(wd.ok)
        r0, c0 = wd.cell(wd.pose[0], wd.pose[1])
        reach = (lab == lab[r0, c0]) if lab[r0, c0] else wd.ok
        ridge = reach & (wd.dist >= ndimage.maximum_filter(wd.dist, size=5) - 1e-6)
        rr, cc = np.nonzero(ridge)
        pts = []
        shift = (rnd * a.spacing / 2)                                  # later rounds stand between the earlier stations
        for k in np.argsort(-wd.dist[rr, cc] + 0.001 * ((rr * 7 + cc * 13 + int(shift * 100)) % 50)):
            x, y = wd.xy(rr[k], cc[k])
            if all(math.hypot(x - p[0], y - p[1]) >= a.spacing for p in pts):
                pts.append((x, y))
        order, cur = [], (wd.pose[0], wd.pose[1])
        while pts:
            nxt = min(pts, key=lambda p: math.hypot(p[0] - cur[0], p[1] - cur[1]))
            pts.remove(nxt); order.append(nxt); cur = nxt
        print(f'round {rnd + 1}/{a.rounds}: {len(order)} stations, {a.views} headings of {a.dwell:.1f} s each', flush=True)
        for s, wp in enumerate(order):
            drive = em.get(a.base + '/drive/status.json')
            if drive['battery_mv'] < 10900:
                print(f"stop: battery {drive['battery_mv']} mV"); grid_sync.sync(a.base); return
            res = 'moved'
            for _ in range(25):
                res = em.step_toward(a.base, wp, a.margin, 0.6, note=f'grid tour, station {s + 1}/{len(order)}')
                if res != 'moved':
                    break
            pose = em.get(a.base + '/api/state')['pose_map']
            if math.hypot(pose[0] - wp[0], pose[1] - wp[1]) > 0.6:
                print(f'station {s + 1}/{len(order)}: could not get there ({res}); skipped', flush=True)
                continue
            for v in range(a.views):
                time.sleep(a.dwell)
                r = em.xd(f'goto 0 0 {360.0 / a.views:.1f} --base --w 0.7 --timeout 20')
                if r.get('result') != 'reached':
                    time.sleep(2)
            try:
                urllib.request.urlopen(urllib.request.Request(a.base + '/api/grid/save', data=b'{}', method='POST'), timeout=30).read()
                info = grid_sync.sync(a.base, quiet=True)
                print(f'station {s + 1}/{len(order)} at map ({pose[0]:+.2f}, {pose[1]:+.2f}): lidar {info["lidar"]["cells_hit"]:,} cells, '
                      f'depth {info["depth"]["voxels_hit"]:,} voxels, {info["stats"]["depth_frames"]:,} depth frames in all; '
                      f'battery {drive["battery_mv"]} mV', flush=True)
            except Exception as exc:
                print(f'station {s + 1}: sync failed: {exc!r}', flush=True)
    print('tour finished')


if __name__ == '__main__':
    main()
