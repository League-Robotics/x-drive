#!/usr/bin/env python3
"""Tie SLAM's current map to the fixed shop frame (the floor camera's), so the
robot's count grids (pis/golem_web/gridmap.py) can be filled.

The robot must be under the floor playfield camera (pis/tools/goto_playfield.py
gets it there). It drives a small cross, and at each point pairs where SLAM
says it is with where AprilCam sees its tag; a rigid fit of those pairs gives
the map -> shop transform, which is posted to the robot. Positions only: the
tag's own angle is not used, so the rotation is as good as the baseline
(0.6 m against a few mm), not as the tag's printed angle.

    uv run --with numpy --with scipy --with pillow pis/tools/grid_anchor.py
"""
import argparse
import json
import math
import subprocess
import sys
import time
import urllib.request
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import explore_map as em


def tag(secs=2.0):
    out = subprocess.run([str(em.HERE / 'tag_now.sh'), str(secs)], capture_output=True, text=True, timeout=40).stdout.split()
    return (float(out[0]) / 100.0, float(out[1]) / 100.0) if len(out) == 4 and int(out[3]) >= 2 else None


def fit(m, w):
    """Rigid 2D: w = R m + t. Returns rot, t, rms."""
    m, w = np.asarray(m), np.asarray(w)
    mc, wc = m.mean(0), w.mean(0)
    H = (m - mc).T @ (w - wc)
    rot = math.atan2(H[0, 1] - H[1, 0], H[0, 0] + H[1, 1])
    c, s = math.cos(rot), math.sin(rot)
    R = np.array([[c, -s], [s, c]])
    t = wc - R @ mc
    return rot, t, float(np.sqrt((((m @ R.T + t) - w) ** 2).sum(1).mean()))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--base', default='http://192.168.4.100')
    ap.add_argument('--arm', type=float, default=0.3, help='half the size of the cross, m')
    ap.add_argument('--free-rotation', action='store_true', help='take the rotation from the sightings, not from the walls')
    a = ap.parse_args()
    pairs = []

    def sight():
        time.sleep(0.8)
        t = tag()
        pm = em.get(a.base + '/api/state')['pose_map']
        if t and pm:
            pairs.append((pm[:2], t))
            print(f'  map ({pm[0]:+.3f}, {pm[1]:+.3f})  <->  shop ({t[0]:+.3f}, {t[1]:+.3f})', flush=True)
        else:
            print('  tag not seen here', flush=True)

    sight()
    if not pairs:
        sys.exit('the floor camera does not see the tag: drive under it first (goto_playfield.py)')
    d = a.arm
    for dx, dy in ((d, 0), (-d, d), (-d, -d), (d, -d), (0, d)):          # east, north, west, south of the start, and back
        r = em.xd(f'goto {dx} {dy} 0 --base --v 0.15 --timeout 15')
        if r.get('result') != 'reached':
            print(f'  move did not finish ({r.get("result")}); carrying on', flush=True)
        sight()
    if len(pairs) < 3:
        sys.exit(f'only {len(pairs)} sightings: not enough to fit')
    rot, t, rms = fit([p[0] for p in pairs], [p[1] for p in pairs])
    if not a.free_rotation:
        # The shop frame is square to the walls, and the lidar sees the walls far more exactly than
        # a 0.6 m baseline of sightings can turn. So take the rotation that puts the walls along
        # the axes (the one nearest the fit), and keep only the shift from the sightings. This
        # also comes out the same every session, because the walls do not move.
        P = np.array(em.get(a.base + '/api/state')['scan'])
        pm = em.get(a.base + '/api/state')['pose_map']
        c0, s0 = math.cos(pm[2]), math.sin(pm[2])
        P = P @ np.array([[c0, s0], [-s0, c0]])                         # base -> map directions
        rng = np.random.default_rng(0)
        z = 0j
        for _ in range(80):
            best = (0, None)
            for _ in range(200):
                i, j = rng.integers(0, len(P), 2)
                d = P[j] - P[i]
                n = np.linalg.norm(d)
                if n < 0.5:
                    continue
                d /= n
                cnt = int((np.abs((P[:, 0] - P[i, 0]) * -d[1] + (P[:, 1] - P[i, 1]) * d[0]) < 0.03).sum())
                if cnt > best[0]:
                    best = (cnt, d)
            if best[1] is not None:
                z += best[0] * np.exp(4j * math.atan2(best[1][1], best[1][0]))
        walls = math.atan2(z.imag, z.real) / 4.0                         # wall direction in the map, mod 90 degrees
        off = ((rot + walls + math.pi / 4) % (math.pi / 2)) - math.pi / 4   # how far the fit leaves the walls from square
        print(f'the fit leaves the walls {math.degrees(off):+.2f} deg off square; rotation set to make them square')
        rot -= off
        c1, s1 = math.cos(rot), math.sin(rot)
        R = np.array([[c1, -s1], [s1, c1]])
        m_, w_ = np.array([p[0] for p in pairs]), np.array([p[1] for p in pairs])
        t = (w_ - m_ @ R.T).mean(0)
        rms = float(np.sqrt((((m_ @ R.T + t) - w_) ** 2).sum(1).mean()))
    spread = float(np.ptp(np.array([p[1] for p in pairs]), axis=0).max())
    print(f'map -> shop: rotation {math.degrees(rot):+.2f} deg, shift ({t[0]:+.3f}, {t[1]:+.3f}) m; {len(pairs)} sightings over {spread:.2f} m, '
          f'fit error {rms * 1000:.1f} mm rms')
    if rms > 0.03 or spread < 0.35:
        sys.exit('fit too poor to use (over 30 mm, or the sightings are too close together): anchor NOT set')
    body = json.dumps({'x': float(t[0]), 'y': float(t[1]), 'rot': rot, 'rms': rms, 'n': len(pairs)}).encode()
    r = urllib.request.urlopen(urllib.request.Request(a.base + '/api/grid/anchor', data=body, method='POST',
                                                      headers={'Content-Type': 'application/json'}), timeout=5).read()
    print('anchor set on the robot:', r.decode()[:160])


if __name__ == '__main__':
    main()
