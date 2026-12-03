#!/usr/bin/env python3
"""Collect lidar hits in the shop frame while the robot drives, out to 12 m (the count grid stops
at the walls, so what the lidar sees through an open door is not in it).

    uv run --with numpy pis/tools/scan_record.py OUT.npz [--secs 600]

Reads /api/state (the scan in base_link) and /api/nav (the pose in the shop) from Golem; skips
moments when the two poses either side of the scan differ (the robot was turning or moving fast).
Writes hit counts on a 5 cm grid, and the places the robot stood.
"""
import argparse, json, math, time, urllib.request
import numpy as np

ap = argparse.ArgumentParser(); ap.add_argument('out'); ap.add_argument('--secs', type=float, default=600)
ap.add_argument('--base', default='http://192.168.4.100'); a = ap.parse_args()
get = lambda p: json.load(urllib.request.urlopen(a.base + p, timeout=4))
R, RES = 12.0, 0.05
n = int(2 * R / RES); hit = np.zeros((n, n), np.uint16); stood = []
t0 = time.time(); used = 0
while time.time() - t0 < a.secs:
    try:
        p0 = get('/api/nav')['pose']; s = get('/api/state'); nav = get('/api/nav'); p1 = nav['pose']
    except Exception:
        time.sleep(1); continue
    if p0 and p1 and s.get('scan') and math.hypot(p1[0] - p0[0], p1[1] - p0[1]) < 0.02 and abs(math.remainder(p1[2] - p0[2], 2 * math.pi)) < 0.01:
        q = np.array(s['scan']); c, sn = math.cos(p1[2]), math.sin(p1[2])
        x, y = c * q[:, 0] - sn * q[:, 1] + p1[0], sn * q[:, 0] + c * q[:, 1] + p1[1]
        ix, iy = ((x + R) / RES).astype(int), ((y + R) / RES).astype(int)
        ok = (ix >= 0) & (ix < n) & (iy >= 0) & (iy < n)
        np.add.at(hit, (iy[ok], ix[ok]), 1); stood.append(p1); used += 1
    if nav.get('goal') is None and time.time() - t0 > 20:
        break
    time.sleep(0.4)
np.savez_compressed(a.out, hit=hit, stood=np.array(stood), R=R, res=RES)
print(f'{used} scans from {len(stood)} poses -> {a.out}')
