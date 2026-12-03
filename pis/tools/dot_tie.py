#!/usr/bin/env python3
"""The robot stands on a white dot looking at a tag: tie its SLAM pose to Eric's frame.

    uv run --with numpy --with opencv-python-headless pis/tools/dot_tie.py DOT [--out pis/scratch/explore/ties.jsonl]

DOT is the dot's number in pis/tools/datums_map.py (1, 2, 3). The robot's centre is taken to be on
the dot (as Eric placed it); the floor camera's view of the dot is recorded as a check. Every 25h9
tag the forward camera sees, at a measured position, gives the robot's heading in the shop frame:
the bearing the tag should have from the dot, less the bearing it is seen at. Writes one line with
the dot, the true shop pose (x, y from the dot, heading from the tags), SLAM's pose and odometry,
and everything seen, so pis/tools/survey_fit.py can fit SLAM's map to these ties.
"""
import argparse, json, math, sys, time, urllib.request
from pathlib import Path

import cv2, numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from wall_tags import sightings                       # noqa: E402
from datums_map import MARKS                          # noqa: E402

BASE = 'http://golem.home'
TAGS = {int(l.split()[1]): (x, y) for l, x, y, k, _ in MARKS if k == 'tag'}
DOTS = {int(l.split()[1]): (x, y) for l, x, y, k, _ in MARKS if k == 'dot'}


def get(u, raw=False):
    with urllib.request.urlopen(u, timeout=5) as r:
        return r.read() if raw else json.load(r)


def main():
    ap = argparse.ArgumentParser(); ap.add_argument('dot', type=int)
    ap.add_argument('--out', default=str(Path(__file__).resolve().parent.parent / 'scratch' / 'explore' / 'ties.jsonl'))
    ap.add_argument('--frames', type=int, default=6)
    ap.add_argument('--ahead', type=float, default=0.0, help='the dot is this far ahead of the centre of rotation (0.25: under the floor camera)')
    a = ap.parse_args()
    DX, DY = DOTS[a.dot]
    dx, dy = DX, DY                  # the robot's centre: refined below once the heading is known
    seen, floor, poses = {}, [], []
    for _ in range(a.frames):
        st = get(BASE + '/api/state')
        img = cv2.imdecode(np.frombuffer(get(BASE + '/api/frame/color.jpg', raw=True), np.uint8), cv2.IMREAD_COLOR)
        for s in sightings(img, (0.0, 0.0, 0.0)):
            seen.setdefault(s['id'], []).append(s)
        floor.append(get(BASE + '/tags/tags.json').get('dots', []))
        poses.append(st['pose_map'])
        time.sleep(0.5)
    heads = []
    for it in range(3 if a.ahead else 1):
      heads = []
      for i, v in seen.items():
        if i not in TAGS:
            continue
        ahead, left = np.median([s['shop'] for s in v], axis=0)
        seen_b = math.atan2(left, ahead)
        true_b = math.atan2(TAGS[i][1] - dy, TAGS[i][0] - dx)
        h = math.remainder(true_b - seen_b, 2 * math.pi)
        rng = float(np.hypot(ahead, left)); true_rng = math.hypot(TAGS[i][0] - dx, TAGS[i][1] - dy)
        heads.append(h)
        if it < (2 if a.ahead else 0):
            continue
        print('tag %d: seen %.2f m at %+.1f deg; from dot %d it is %.2f m away -> heading %.1f deg (range off %+.2f m)'
              % (i, rng, math.degrees(seen_b), a.dot, true_rng, math.degrees(h), rng - true_rng))
      if heads and a.ahead:
        hh = math.atan2(np.mean(np.sin(heads)), np.mean(np.cos(heads)))
        dx, dy = DX - a.ahead * math.cos(hh), DY - a.ahead * math.sin(hh)
    pm = np.median(poses, axis=0).tolist()
    rec = {'t': round(time.time(), 1), 'dot': a.dot, 'dot_ahead_m': a.ahead, 'shop_xy': [round(dx, 3), round(dy, 3)],
           'shop_heading': (float(np.degrees(math.atan2(np.mean(np.sin(heads)), np.mean(np.cos(heads))))) if heads else None),
           'pose_map': pm, 'tags': {str(i): [s['shop'] for s in v] for i, v in seen.items()},
           'floor_dots_px': floor[-1]}
    with open(a.out, 'a') as f:
        f.write(json.dumps(rec) + '\n')
    print('dot %d: SLAM pose %s; shop heading %s; floor camera dots %s'
          % (a.dot, [round(v, 3) for v in pm], '%.1f' % rec['shop_heading'] if heads else 'none (no measured tag in view)',
             [d['centre'] for d in rec['floor_dots_px']]))


if __name__ == '__main__':
    main()
