#!/usr/bin/env python3
"""Log every ceiling-tag sighting with the robot's pose, for surveying the ceiling tags later.

    uv run pis/tools/ceiling_log.py OUT.jsonl [--secs 600]

Polls http://golem.home/ceiling/tags.json (tags with 'ray', the lens-corrected direction from the
ceiling camera) and /api/nav (the robot's pose in the shop) about 4 times a second; writes one JSON
line per new frame that has tags: {t, frame, pose, tags: [{family, id, centre, ray, side_px}]}.
"""
import argparse, json, time, urllib.request

ap = argparse.ArgumentParser(); ap.add_argument('out'); ap.add_argument('--secs', type=float, default=600)
a = ap.parse_args()
get = lambda u: json.load(urllib.request.urlopen(u, timeout=4))
last, n, t0 = None, 0, time.time()
with open(a.out, 'a') as f:
    while time.time() - t0 < a.secs:
        try:
            c = get('http://golem.home/ceiling/tags.json'); p = get('http://192.168.4.100/api/nav')['pose']
        except Exception:
            time.sleep(0.5); continue
        if c.get('frame') != last and c.get('tags') and p:
            last = c['frame']; n += 1
            f.write(json.dumps({'t': c['t'], 'frame': c['frame'], 'pose': p, 'tags': [{k: tg.get(k) for k in ('family', 'id', 'centre', 'ray', 'side_px')} for tg in c['tags']]}) + '\n'); f.flush()
        time.sleep(0.25)
print(n, 'frames with ceiling tags ->', a.out)
