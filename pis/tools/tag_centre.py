#!/usr/bin/env python3
"""Move the robot until a floor tag is in the middle of heimdall's downward camera.

    uv run pis/tools/tag_centre.py [--id 14] [--family 36h11]

Reads http://golem.home/tags/tags.json (1920 x 1080 pixels), and moves with short timed velocity
bursts (`xd vel`), not go-to moves: go-tos of a few centimetres stall on stiction and set off the
drive node's 'stuck, turn 30 degrees' recovery. Picture up is the robot's forward, picture left
its left. --mpp is the rough scale near the middle of the picture; the loop corrects for it being off.
"""
import argparse, json, math, subprocess, time, urllib.request

ap = argparse.ArgumentParser()
ap.add_argument('--id', type=int, default=14)
ap.add_argument('--family', default='36h11')
ap.add_argument('--mpp', type=float, default=0.0003, help='metres per pixel near the middle')
ap.add_argument('--tol', type=float, default=12, help='pixels')
ap.add_argument('--v', type=float, default=0.05)
a = ap.parse_args()


def tag():
    time.sleep(1.0)
    for _ in range(6):
        d = json.load(urllib.request.urlopen('http://golem.home/tags/tags.json', timeout=5))
        for t in d.get('tags', []):
            if t['family'] == a.family and t['id'] == a.id:
                return t, d['size']
        time.sleep(0.5)
    return None, None


for step in range(12):
    t, (w, h) = tag()
    if t is None:
        raise SystemExit('tag %s #%d not in view' % (a.family, a.id))
    ex, ey = t['centre'][0] - w / 2, t['centre'][1] - h / 2
    print('step %d: tag at (%.1f, %.1f), off centre by (%.1f, %.1f) px, side %.1f px' % (step, *t['centre'], ex, ey, t['side_px']))
    if abs(ex) < a.tol and abs(ey) < a.tol:
        print('centred'); break
    fwd, left = -ey * a.mpp * 0.8, -ex * a.mpp * 0.8       # tag above centre: drive forward; tag left: move left
    d = math.hypot(fwd, left)
    secs = max(0.3, d / a.v)
    subprocess.run(['./pis/thor.sh', '/opt/xdrive_base/xd vel %.4f %.4f 0 %.2f' % (fwd / secs, left / secs, secs)], capture_output=True)
    time.sleep(0.8)
nav = json.load(urllib.request.urlopen('http://192.168.4.100/api/nav', timeout=5))
print('robot in the shop', nav['pose'], 'fit', nav['loc'].get('score'))
