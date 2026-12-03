#!/usr/bin/env python3
"""Where the ceiling tags are, in the shop frame, from logged sightings (pis/tools/ceiling_log.py).

    uv run --with numpy pis/tools/ceiling_survey.py pis/scratch/data/ceiling_*.jsonl

Each sighting has the robot's pose (lidar localiser, shop frame) and the tag's 'ray': its direction
from the ceiling camera, lens distortion removed (calibrated by AprilCam, 2026-12-02). Known (Eric):
the ceiling tags are all 2.62 m above the floor and 155 mm square; the camera is 6 cm ahead of the
centre of rotation. Unknown: the camera's height, and how it is turned on the robot (looking up,
the picture may be mirrored). The camera's height comes from the tags' size in the picture; the
turn and the mirror are fitted so that each tag's sightings land on one spot.

Writes pis/slam/ceiling_tags.json: every tag seen in enough sightings, its shop position, scatter.
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

CEIL, SIZE, AHEAD = 2.62, 0.155, 0.06
HERE = Path(__file__).resolve().parent
LENS = json.load(open(HERE.parent / 'slam' / 'ceilingcam_intrinsics.json'))
F = float(np.mean([LENS['camera_matrix'][0][0], LENS['camera_matrix'][1][1]]))


def load(paths, v_max=0.04, w_max=math.radians(3)):
    """Sightings taken while the robot was nearly still (from the poses either side): moving, the
    picture and the pose are a fraction of a second apart, which at 2 m up is centimetres."""
    recs = [json.loads(line) for p in paths for line in open(p)]
    recs.sort(key=lambda d: d['t'])
    rows, kept, total = [], 0, 0
    for k, d in enumerate(recs):
        a, b = recs[max(0, k - 1)], recs[min(len(recs) - 1, k + 1)]
        dt = b['t'] - a['t']
        still = dt > 0 and dt < 2.0 and math.hypot(b['pose'][0] - a['pose'][0], b['pose'][1] - a['pose'][1]) / dt < v_max \
            and abs(math.remainder(b['pose'][2] - a['pose'][2], 2 * math.pi)) / dt < w_max
        for t in d['tags']:
            if t.get('ray') and t.get('side_px'):
                total += 1
                if still:
                    kept += 1
                    rows.append((d['pose'], t['id'], t['ray'], t['side_px']))
    print('%d of %d sightings taken with the robot still' % (kept, total))
    return rows


def positions(rows, H, yaw, mirror):
    """Shop (x, y) of each sighting for a camera at height H, turned yaw on the robot, mirrored or not."""
    D = CEIL - H
    out = []
    c, s = math.cos(yaw), math.sin(yaw)
    for (x, y, th), tid, (rx, ry), _ in rows:
        u, v = rx * D, (-ry if mirror else ry) * D           # on the ceiling, camera axes
        fwd, left = c * u - s * v + AHEAD, s * u + c * v     # robot frame
        out.append((tid, x + math.cos(th) * fwd - math.sin(th) * left, y + math.sin(th) * fwd + math.cos(th) * left))
    return out


def scatter(pos):
    by = {}
    for tid, px, py in pos:
        by.setdefault(tid, []).append((px, py))
    s = [np.linalg.norm(np.array(v) - np.mean(v, axis=0), axis=1) for v in by.values() if len(v) >= 5]
    return float(np.sqrt(np.mean(np.concatenate(s) ** 2))) if s else 9.0, by


def main():
    rows = load(sys.argv[1:])
    # The camera's height: tag distance from its size in the picture (side ~ F * SIZE / distance,
    # good enough near the middle of the picture where the tag faces the camera).
    dist = np.array([F * SIZE / s for _, _, _, s in rows])
    near_mid = np.array([math.hypot(*r) < 0.25 for _, _, r, _ in rows])
    H = CEIL - float(np.median(dist[near_mid] if near_mid.sum() > 10 else dist))
    print('%d sightings of %d tags; camera %.3f m above the floor (from the tags\' size; %d near the middle of the picture)'
          % (len(rows), len({r[1] for r in rows}), H, near_mid.sum()))
    best = None
    for mirror in (False, True):
        for yaw_deg in range(0, 360, 2):
            sc, _ = scatter(positions(rows, H, math.radians(yaw_deg), mirror))
            if best is None or sc < best[0]:
                best = (sc, yaw_deg, mirror)
    sc, yaw_deg, mirror = best
    for d in np.arange(-2, 2.01, 0.25):
        s2, _ = scatter(positions(rows, H, math.radians(yaw_deg + d), mirror))
        if s2 < sc:
            sc, best = s2, (s2, yaw_deg + d, mirror)
    sc, yaw_deg, mirror = best
    # The height too: with sightings from many places, the wrong height spreads a tag's sightings.
    size_H = H
    for h2 in np.arange(0.25, 0.60, 0.005):
        for d in np.arange(-1.0, 1.01, 0.25):
            s2, _ = scatter(positions(rows, h2, math.radians(yaw_deg + d), mirror))
            if s2 < sc:
                sc, H, best = s2, float(h2), (s2, yaw_deg + d, mirror)
    sc, yaw_deg, mirror = best
    print('camera height from the fit %.3f m (from the tags\' size %.3f m)' % (H, size_H))
    print('camera turned %.2f deg on the robot, %s; sightings of one tag scatter %.1f cm rms' % (yaw_deg, 'mirrored' if mirror else 'not mirrored', sc * 100))
    _, by = scatter(positions(rows, H, math.radians(yaw_deg), mirror))
    tags = {}
    for tid, v in sorted(by.items()):
        v = np.array(v)
        if len(v) < 5:
            continue
        m = v.mean(0)
        tags[str(tid)] = {'x': round(float(m[0]), 3), 'y': round(float(m[1]), 3), 'n': len(v),
                          'scatter_m': round(float(np.sqrt(np.mean(np.sum((v - m) ** 2, 1)))), 3),
                          'west_m': round(float(m[1]) + 0.765, 3), 'north_m': round(float(m[0]) - 2.5, 3)}
        print('  tag %3d: shop (%6.3f, %6.3f)  site %5.2f m west, %5.2f m north  (%d sightings, %.1f cm scatter)'
              % (tid, m[0], m[1], m[1] + 0.765, m[0] - 2.5, len(v), tags[str(tid)]['scatter_m'] * 100))
    json.dump({'camera_height_m': round(H, 3), 'camera_yaw_deg': round(yaw_deg, 2), 'mirrored': mirror,
               'scatter_m': round(sc, 3), 'ceiling_m': CEIL, 'tag_size_m': SIZE, 'tags': tags,
               'site': 'west_m, north_m: from the site origin (tag 2), using shop y -0.765 and x 2.5 for the zero lines'},
              open(HERE.parent / 'slam' / 'ceiling_tags.json', 'w'), indent=1)


if __name__ == '__main__':
    main()
