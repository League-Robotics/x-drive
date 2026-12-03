#!/usr/bin/env python3
"""Tie SLAM's map to the shop frame from paired poses, and switch on following SLAM outside.

    uv run --with numpy pis/tools/slam_anchor.py [--secs 40] [X Y ...]

Drives to each shop point given (the navigator), and at each, standing still, records SLAM's pose
(/api/state pose_map) and the lidar localiser's shop pose (/api/nav). Fits shop = R map + t, then
POSTs the anchor (/api/grid/anchor, count_from_x 2.65: count only outside the north wall) and
hold (/api/nav/fit {hold: true}). Inside the shop the two agree to about 2 cm (2026-12-02).
"""
import argparse, json, math, time, urllib.request
import numpy as np
ap = argparse.ArgumentParser(); ap.add_argument('pts', nargs='*', type=float); ap.add_argument('--base', default='http://192.168.4.100'); a = ap.parse_args()
def call(p, body=None):
    r = urllib.request.Request(a.base + p, data=None if body is None else json.dumps(body).encode())
    return json.load(urllib.request.urlopen(r, timeout=6))
pairs = []
goals = list(zip(a.pts[::2], a.pts[1::2])) or [None]
for g in goals:
    if g:
        call('/api/nav/goto', {'points': [g], 'vmax': 0.2})
        t0 = time.time()
        while time.time() - t0 < 60 and call('/api/nav')['goal'] is not None:
            time.sleep(0.5)
    time.sleep(2.0)
    for _ in range(6):
        n0 = call('/api/nav'); s = call('/api/state'); n1 = call('/api/nav')
        if n0['pose'] and n1['pose'] and s.get('pose_map') and math.hypot(n1['pose'][0] - n0['pose'][0], n1['pose'][1] - n0['pose'][1]) < 0.003 and n1['loc'].get('score', 0) > 1.0:
            pairs.append((s['pose_map'], n1['pose']))
        time.sleep(0.4)
    print('at', g, len(pairs), 'pairs so far')
A = np.array([p[0][:2] for p in pairs]); B = np.array([p[1][:2] for p in pairs])
ca, cb = A.mean(0), B.mean(0); H = (A - ca).T @ (B - cb); U, _, Vt = np.linalg.svd(H); R = Vt.T @ U.T
if np.linalg.det(R) < 0:
    Vt[1] *= -1; R = Vt.T @ U.T
rot = math.atan2(R[1, 0], R[0, 0])
dth = [math.remainder(p[1][2] - p[0][2], 2 * math.pi) for p in pairs]
rot = math.atan2(np.mean(np.sin(dth)), np.mean(np.cos(dth))) if np.ptp(A, axis=0).max() < 0.3 else rot   # one spot: take the heading difference
c, s_ = math.cos(rot), math.sin(rot); t = cb - np.array([[c, -s_], [s_, c]]) @ ca
res = np.linalg.norm(A @ np.array([[c, -s_], [s_, c]]).T + t - B, axis=1)
for (pm, ps), r_ in zip(pairs, res):
    print('  shop (%.3f, %.3f)  mismatch %.3f m' % (ps[0], ps[1], r_))
print('map -> shop: rot %.2f deg, t (%.3f, %.3f), %d pairs, residual %.3f m rms' % (math.degrees(rot), t[0], t[1], len(pairs), np.sqrt((res ** 2).mean())))
print(call('/api/grid/anchor', {'x': float(t[0]), 'y': float(t[1]), 'rot': rot, 'count_from_x': 2.65, 'rms': float(np.sqrt((res ** 2).mean())), 'n': len(pairs)}))
call('/api/nav/fit', {'hold': True}); print('hold on')
