#!/usr/bin/env python3
"""Photograph every side of every bench: from the surface model's bench boxes
(build_surfaces.py, surfaces.json), make viewpoints along each side at a
standoff, facing the bench; drive to each one that the planner can reach on
the SLAM map and take stills (straight on, and a little to each side), added
to the same capture folder as capture_tour.py's.

    uv run --with numpy --with scipy --with pillow pis/tools/capture_benches.py pis/slam/capture/NAME

Reports which sides it could not get to. The boxes are in the SLAM map's
frame, so this must run on the same map the capture was made in.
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


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('capture', type=Path)
    ap.add_argument('--base', default='http://192.168.4.100')
    ap.add_argument('--standoff', type=float, default=0.75, help='robot centre to the bench face, m')
    ap.add_argument('--every', type=float, default=0.7, help='viewpoints this far apart along a side, m')
    ap.add_argument('--margin', type=float, default=0.02)
    ap.add_argument('--fan', type=float, default=28.0, help='also look this many degrees to each side')
    a = ap.parse_args()
    index_path = a.capture / 'index.json'
    index = json.loads(index_path.read_text()) if index_path.exists() else []

    # Viewpoints straight from the SLAM map: drivable spots a standoff away from something (a
    # bench side, a wall), spaced along the way, each facing the nearest thing. This walks round
    # every side of every bench that can be reached, with no need to know what is a bench.
    wd = em.World(a.base, set(), a.margin)
    import numpy as np
    from scipy import ndimage
    lab, _ = ndimage.label(wd.ok)
    r0, c0 = wd.cell(wd.pose[0], wd.pose[1])
    reach = lab == lab[r0, c0] if lab[r0, c0] else wd.ok
    band = reach & (wd.dist > a.standoff - 0.12) & (wd.dist < a.standoff + 0.10)
    gy, gx = np.gradient(wd.dist)                              # rows go down, so +gy is toward -y
    rr, cc = np.nonzero(band)
    views = []
    for k in np.argsort(rr * 100003 + cc):                      # a fixed order: the result does not depend on chance
        x, y = wd.xy(rr[k], cc[k])
        if all(math.hypot(x - v[2], y - v[3]) >= a.every for v in views):
            yaw = math.atan2(gy[rr[k], cc[k]], -gx[rr[k], cc[k]])    # toward the nearest obstacle
            views.append(('map', 'ring', x, y, yaw))
    print(f'{len(views)} viewpoints, each {a.standoff:.2f} m from something and at least {a.every:.1f} m apart', flush=True)
    order, cur = [], (wd.pose[0], wd.pose[1])
    while views:
        nxt = min(views, key=lambda v: math.hypot(v[2] - cur[0], v[3] - cur[1]))
        views.remove(nxt); order.append(nxt); cur = (nxt[2], nxt[3])
    em.save_map(a.base, wd, 'capture_' + a.capture.name)       # the map these viewpoints belong to

    def still(info):
        time.sleep(0.9)
        k = len(index)
        for tag in 'ab':
            try:
                (a.capture / f'{k:04d}_{tag}.zip').write_bytes(em.get(a.base + '/api/keyframe.zip', binary=True, timeout=10))
            except OSError as exc:
                print('   no keyframe:', exc); return
            if tag == 'a':
                time.sleep(0.6)
        index.append(dict(info, n=k, t=time.time()))
        index_path.write_text(json.dumps(index))

    for j, (k, side, x, y, yaw) in enumerate(order):
        if em.get(a.base + '/drive/status.json')['battery_mv'] < 10900:
            print('stop: battery low'); break
        res = 'moved'
        for _ in range(25):
            res = step_toward(a.base, (x, y), a.margin, 0.6, note=f'photo viewpoint {j + 1}/{len(order)}')
            if res != 'moved':
                break
        pose = em.get(a.base + '/api/state')['pose_map']
        off = math.hypot(pose[0] - x, pose[1] - y)
        print(f'viewpoint {j + 1}/{len(order)} ({res}, {off:.2f} m off); {len(index)} stills', flush=True)
        if off > 0.45:
            continue
        for d in (0.0, a.fan, -a.fan):
            pose = em.get(a.base + '/api/state')['pose_map']
            turn = math.degrees((yaw + math.radians(d) - pose[2] + math.pi) % (2 * math.pi) - math.pi)
            if abs(turn) > 3:
                em.xd(f'goto 0 0 {turn:.1f} --base --w 0.7 --timeout 20')
            still({'viewpoint': j, 'fan': d, 'facing': yaw})
    print(f'done: {len(index)} stills in {a.capture}')


if __name__ == '__main__':
    main()
