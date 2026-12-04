#!/usr/bin/env python3
"""Walk the robot along a line in the yard in short velocity bursts, keeping a floor-camera frame
(full resolution) and every pose at each stop, to find marks on the floor (Eric's white crosses).

    uv run -q pis/tools/line_walk.py OUTDIR --x 2.6 --y1 10.0 [--step 0.25] [--heading 90]

Shop frame (x north, y west). Pose from the navigator (/api/nav pose: SLAM through the anchor
outside, after pis/tools/slam_anchor.py). Each step: turn back to the heading if more than 4 deg
off, then one burst (`xdq vel`) that goes --step along the heading and pulls back toward x = --x
(at most 0.12 m per step). Stops at y >= --y1 (or <= when walking east), at 10.9 V, or after 4
steps in a row that barely moved. Writes OUTDIR/NNN.jpg and OUTDIR/walk.jsonl.
"""
import argparse, json, math, subprocess, sys, time, urllib.request
from pathlib import Path

import cv2, numpy as np

HERE = Path(__file__).resolve().parent
B = 'http://golem.home'
sys.path.insert(0, str(HERE))
import cross_find                     # noqa: E402


def get(path, raw=False, timeout=8, tries=4):
    for k in range(tries):                       # the radio drops a request now and then outside
        try:
            with urllib.request.urlopen(B + path, timeout=timeout) as r:
                return r.read() if raw else json.load(r)
        except (OSError, ValueError):
            if k == tries - 1:
                raise
            time.sleep(1.0)


def xdq(args, timeout=30):
    p = subprocess.run([str(HERE.parent / 'thor.sh'), '/opt/xdrive_base/xdq ' + args],
                       capture_output=True, text=True, timeout=timeout)
    return p.stdout.strip().splitlines()[-1:] or [p.stderr[-200:]]


def poses():
    nav, st, dr = get('/api/nav'), get('/api/state'), get('/drive/status.json')
    return {'shop': nav.get('pose'), 'score': (nav.get('loc') or {}).get('score'), 'map': st.get('pose_map'),
            'odom': [dr['x'], dr['y'], math.radians(dr['yaw_deg'])], 'mv': dr['battery_mv'], 'note': dr.get('note')}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('out'); ap.add_argument('--x', type=float, default=2.6); ap.add_argument('--y1', type=float, default=10.0)
    ap.add_argument('--step', type=float, default=0.25); ap.add_argument('--heading', type=float, default=90.0)
    ap.add_argument('--v', type=float, default=0.25); ap.add_argument('--start', type=int, default=0)
    ap.add_argument('--stop-on-cross', action='store_true')
    a = ap.parse_args()
    out = Path(a.out); out.mkdir(parents=True, exist_ok=True)
    h = math.radians(a.heading)
    sgn = 1 if math.sin(h) > 0 else -1          # walking west (+y) or east
    still, i = 0, a.start
    with open(out / 'walk.jsonl', 'a') as f:
        while True:
            # a floor frame taken after the move ended: wait for the reader's frame count to go up twice
            f0 = get('/tags/tags.json').get('frame'); t0 = time.time()
            while time.time() - t0 < 4:
                time.sleep(0.2)
                tags = get('/tags/tags.json')
                if tags.get('frame', 0) >= (f0 or 0) + 2:
                    break
            p = poses()
            jpg = get('/tags/full.jpg', raw=True)
            (out / ('%03d.jpg' % i)).write_bytes(jpg)
            cr = cross_find.find(cv2.imdecode(np.frombuffer(jpg, np.uint8), cv2.IMREAD_COLOR))
            rec = {'i': i, 't': time.time(), **p, 'cross': cr, 'floor': {k: tags.get(k) for k in ('tags', 'dots', 'lines')}}
            f.write(json.dumps(rec) + '\n'); f.flush()
            x, y, th = p['shop']
            print('%03d shop (%.2f, %.2f, %.0f deg) fit %s  %.2f V  cross %s' % (i, x, y, math.degrees(th), p['score'], p['mv'] / 1000, cr and cr['centre_m']), flush=True)
            i += 1
            if a.stop_on_cross and cr and cr['in_view'] and i > a.start + 2:
                print('cross in view: stopping', flush=True); break
            if p['mv'] < 10900 or (sgn * (y - a.y1) >= 0):
                break
            err = math.remainder(h - th, 2 * math.pi)
            if abs(err) > math.radians(4):
                w = math.copysign(0.6, err)
                xdq('vel -- 0 0 %.2f %.2f' % (w, abs(err) / 0.6))
                time.sleep(0.3)
                x, y, th = get('/api/nav')['pose']
            # body frame: ahead along the heading, sideways pull toward the line x = a.x
            dx = max(-0.12, min(0.12, a.x - x))                 # want to move this much in shop x
            # shop direction of travel (cos h, sin h); body left = (-sin th, cos th)
            ahead = a.step
            left = dx / (-math.sin(th)) if abs(math.sin(th)) > 0.5 else 0.0
            left = max(-0.12, min(0.12, left))
            secs = max(ahead, abs(left)) / a.v
            xdq('vel -- %.3f %.3f 0 %.2f' % (ahead / secs, left / secs, secs))
            q = get('/api/nav')['pose']
            moved = math.hypot(q[0] - x, q[1] - y)
            still = still + 1 if moved < 0.05 else 0
            if still >= 4:
                print('not moving: stopping', flush=True)
                break


if __name__ == '__main__':
    main()
