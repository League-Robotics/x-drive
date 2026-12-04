#!/usr/bin/env python3
"""The robot stands with one of Eric's white crosses under its floor camera: find it in a few fresh
frames and log where it is, in the shop frame (navigator pose) and the SLAM map frame, with every
pose, and any 25h9 tags the forward camera sees from there (to tie the spot to taped tags).

    uv run -q --with numpy --with opencv-python-headless pis/tools/cross_log.py OUT.jsonl LABEL [--frames 3]

Prints one line: the cross's median position. Exit 1 when no frame showed a cross.
"""
import argparse, json, math, sys, time, urllib.request
from pathlib import Path

import cv2, numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import cross_find                     # noqa: E402
from wall_tags import sightings       # noqa: E402

B = 'http://golem.home'


def get(path, raw=False):
    with urllib.request.urlopen(B + path, timeout=8) as r:
        return r.read() if raw else json.load(r)


def place(pose, ahead, left):
    X, Y, th = pose
    return [X + math.cos(th) * ahead - math.sin(th) * left, Y + math.sin(th) * ahead + math.cos(th) * left]


def main():
    ap = argparse.ArgumentParser(); ap.add_argument('out'); ap.add_argument('label')
    ap.add_argument('--frames', type=int, default=3); a = ap.parse_args()
    time.sleep(1.5)                                    # let a frame taken after the last move arrive
    hits, rec = [], {'label': a.label, 't': time.time(), 'frames': []}
    last = None
    for k in range(a.frames * 3):
        tg = get('/tags/tags.json')
        if tg.get('frame') == last:
            time.sleep(0.25); continue
        last = tg.get('frame')
        img = cv2.imdecode(np.frombuffer(get('/tags/full.jpg', raw=True), np.uint8), cv2.IMREAD_COLOR)
        nav, st, dr = get('/api/nav'), get('/api/state'), get('/drive/status.json')
        r = cross_find.find(img)
        f = {'shop': nav['pose'], 'score': (nav.get('loc') or {}).get('score'), 'map': st['pose_map'],
             'odom': [dr['x'], dr['y'], math.radians(dr['yaw_deg'])], 'cross': r}
        if r and r['in_view']:
            f['cross_shop'] = place(nav['pose'], *r['centre_m'])
            f['cross_map'] = place(st['pose_map'], *r['centre_m'])
            hits.append(f)
            cv2.imwrite(str(Path(a.out).with_suffix('')) + '_%s_%d.jpg' % (a.label, len(hits)),
                        cv2.resize(cross_find.draw(img, r), (960, 540)))
        rec['frames'].append(f)
        if len(hits) >= a.frames:
            break
    col = cv2.imdecode(np.frombuffer(get('/api/frame/color.jpg', raw=True), np.uint8), cv2.IMREAD_COLOR)
    rec['tags'] = sightings(col, get('/api/nav')['pose'])
    if hits:
        rec['cross_shop'] = np.median([h['cross_shop'] for h in hits], 0).round(4).tolist()
        rec['cross_map'] = np.median([h['cross_map'] for h in hits], 0).round(4).tolist()
        rec['cross_odom'] = np.median([place(h['odom'], *h['cross']['centre_m']) for h in hits], 0).round(4).tolist()
    with open(a.out, 'a') as fo:
        fo.write(json.dumps(rec, default=float) + '\n')
    print(a.label, 'cross shop', rec.get('cross_shop'), 'map', rec.get('cross_map'), 'odom', rec.get('cross_odom'),
          '%d/%d frames' % (len(hits), len(rec['frames'])), 'tags', [(t['id'], round(t.get('range_m', 0), 2)) for t in rec['tags']])
    sys.exit(0 if hits else 1)


if __name__ == '__main__':
    main()
