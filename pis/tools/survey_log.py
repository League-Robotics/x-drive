#!/usr/bin/env python3
"""Log every datum mark the robot sees while it stands still, placed in the SLAM map frame.

    uv run --with numpy --with opencv-python-headless pis/tools/survey_log.py OUT.jsonl [--secs 3600]

Runs on the Mac beside an explorer (pis/tools/explore_map.py). Whenever the robot's SLAM pose
(/api/state pose_map) holds still across a grab, it records:

  kind 'wall':  25h9 tags (155 mm, upright) in the forward colour camera, posed from their size
                (pis/tools/wall_tags.py's sightings()), carried into the map frame;
  kind 'ceiling': tags (25h9) in heimdall's ceiling camera (/ceiling/tags.json), raw: pixel centre,
                size, and 'ray' (lens-corrected direction) when the reader has the camera's intrinsics;
  kind 'floor': tags (36h11, 25h9), white dots and white lines from heimdall's floor camera
                (/tags/tags.json, floor_m = [ahead, left] of the centre of rotation), into the map frame.

Each line also carries the shop pose from the navigator when it knows one, so the map frame can be
tied to the shop frame afterwards (pis/tools/survey_fit.py) by the measured datums in
pis/slam/datums.md. SLAM poses outside drift less than the shop localiser's (pis/README.md).
"""
import argparse, json, math, sys, time, urllib.request
from pathlib import Path

import cv2, numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from wall_tags import sightings      # noqa: E402  (shop-frame maths, fed a map-frame pose here)


def get(u, raw=False, timeout=5):
    with urllib.request.urlopen(u, timeout=timeout) as r:
        return r.read() if raw else json.load(r)


def still(p0, p1):
    return (p0 and p1 and math.hypot(p1[0] - p0[0], p1[1] - p0[1]) < 0.005
            and abs(math.remainder(p1[2] - p0[2], 2 * math.pi)) < math.radians(0.4))


def sightings_shop(img, pose, tid):
    for s in sightings(img, pose):
        if s['id'] == tid:
            return s['shop']
    return None


def to_map(pose, ahead, left):
    X, Y, th = pose
    return [round(X + math.cos(th) * ahead - math.sin(th) * left, 3), round(Y + math.sin(th) * ahead + math.cos(th) * left, 3)]


def main():
    ap = argparse.ArgumentParser(); ap.add_argument('out'); ap.add_argument('--secs', type=float, default=3600)
    ap.add_argument('--base', default='http://golem.home'); a = ap.parse_args()
    t0, last_floor, last_ceil, n = time.time(), None, None, {'wall': 0, 'floor': 0}
    with open(a.out, 'a') as f:
        while time.time() - t0 < a.secs:
            try:
                p0 = get(a.base + '/api/state')['pose_map']
                s0 = get(a.base + '/api/nav').get('pose')
                jpg = get(a.base + '/api/frame/color.jpg', raw=True)
                fl = get(a.base + '/tags/tags.json')
                ce = get(a.base + '/ceiling/tags.json')
                st = get(a.base + '/api/state'); p1 = st['pose_map']
                shop = get(a.base + '/api/nav').get('pose')
            except Exception:
                time.sleep(1); continue
            # Still: by the shop localiser when it has a pose (inside; good to ~2 cm), else by SLAM.
            if not (still(s0, shop) if (s0 and shop) else still(p0, p1)):
                time.sleep(0.3); continue
            now = round(time.time(), 2)
            img = cv2.imdecode(np.frombuffer(jpg, np.uint8), cv2.IMREAD_COLOR)
            for s in sightings(img, p1):
                s['map'] = s.pop('shop')
                for k in ('west_m', 'north_m'):
                    s.pop(k, None)
                if shop:
                    s['shop'] = sightings_shop(img, shop, s['id'])
                f.write(json.dumps({'kind': 'wall', 't': now, 'pose_map': p1, 'pose_shop': shop, **s}) + '\n')
                n['wall'] += 1
                print('wall tag %d at map (%+.2f, %+.2f), %.2f m up, %.1f m away' % (s['id'], *s['map'], s['height_m'], s['range_m']), flush=True)
            if fl.get('frame') != last_floor and (fl.get('tags') or fl.get('dots') or fl.get('lines')):
                last_floor = fl['frame']
                rec = {'kind': 'floor', 't': now, 'pose_map': p1, 'pose_shop': shop, 'tags': [], 'dots': [], 'lines': []}
                for t in fl.get('tags', []):
                    if t.get('floor_m'):
                        rec['tags'].append({'family': t['family'], 'id': t['id'], 'floor_m': t['floor_m'], 'map': to_map(p1, *t['floor_m']),
                                            'shop': to_map(shop, *t['floor_m']) if shop else None})
                for d in fl.get('dots', []):
                    if d.get('floor_m'):
                        rec['dots'].append({'floor_m': d['floor_m'], 'map': to_map(p1, *d['floor_m']), 'shop': to_map(shop, *d['floor_m']) if shop else None})
                for l in fl.get('lines', []):
                    ends = l.get('floor_m')
                    if ends and len(ends) == 2:
                        rec['lines'].append({'map': [to_map(p1, *ends[0]), to_map(p1, *ends[1])],
                                             'shop': [to_map(shop, *ends[0]), to_map(shop, *ends[1])] if shop else None})
                if rec['tags'] or rec['dots'] or rec['lines']:
                    f.write(json.dumps(rec) + '\n'); n['floor'] += 1
                    print('floor: tags %s, %d dots, %d lines' % ([(t['family'], t['id']) for t in rec['tags']], len(rec['dots']), len(rec['lines'])), flush=True)
            if ce.get('frame') != last_ceil and ce.get('tags'):
                last_ceil = ce['frame']
                tags = [{'family': t['family'], 'id': t['id'], 'centre': t['centre'], 'side_px': t.get('side_px'), 'ray': t.get('ray')} for t in ce['tags']]
                f.write(json.dumps({'kind': 'ceiling', 't': now, 'pose_map': p1, 'pose_shop': shop, 'tags': tags}) + '\n'); n['ceiling'] = n.get('ceiling', 0) + 1
                print('ceiling: tags %s' % [(t['family'], t['id']) for t in tags], flush=True)
            f.flush()
            time.sleep(0.4)
    print(n, '->', a.out)


if __name__ == '__main__':
    main()
