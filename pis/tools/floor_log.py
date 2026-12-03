#!/usr/bin/env python3
"""Log what heimdall's floor camera finds (tags, lines, dots, with floor positions) while the robot
stands still, with its shop pose. One JSON line per frame that found anything.

    uv run pis/tools/floor_log.py OUT.jsonl [--secs 900]
"""
import argparse, json, math, time, urllib.request
ap = argparse.ArgumentParser(); ap.add_argument('out'); ap.add_argument('--secs', type=float, default=900); a = ap.parse_args()
get = lambda u: json.load(urllib.request.urlopen(u, timeout=4))
last, n, t0 = None, 0, time.time()
with open(a.out, 'a') as f:
    while time.time() - t0 < a.secs:
        try:
            p0 = get('http://192.168.4.100/api/nav')['pose']; d = get('http://golem.home/tags/tags.json'); p1 = get('http://192.168.4.100/api/nav')['pose']
        except Exception:
            time.sleep(0.5); continue
        still = p0 and p1 and math.hypot(p1[0] - p0[0], p1[1] - p0[1]) < 0.004 and abs(math.remainder(p1[2] - p0[2], 2 * math.pi)) < math.radians(0.3)
        if still and d.get('frame') != last and (d.get('tags') or d.get('lines') or d.get('dots')):
            last = d['frame']; n += 1
            f.write(json.dumps({'t': d['t'], 'pose': p1, 'tags': d.get('tags', []), 'lines': d.get('lines', []), 'dots': d.get('dots', [])}) + '\n'); f.flush()
        time.sleep(0.3)
print(n, 'frames ->', a.out)
