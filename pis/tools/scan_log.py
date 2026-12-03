#!/usr/bin/env python3
"""Record every lidar sweep Golem gives, with the poses that go with it, for building a map offline.

    uv run --with numpy pis/tools/scan_log.py OUT.npz [--secs 900]

Polls /api/state (the sweep in base_link, odometry pose, SLAM's map pose) and /api/nav (the pose in
the shop) about 3 times a second, and keeps a sample only when the odometry pose did not change
across the poll (the sweep and the pose are then from the same place). Stops at --secs or Ctrl-C.
Writes: pts (all sweeps' points, concatenated), start (index of each sweep's first point), odom,
map, shop (poses, NaN where missing), t.
"""
import argparse
import json
import math
import signal
import time
import urllib.request

import numpy as np

ap = argparse.ArgumentParser()
ap.add_argument('out')
ap.add_argument('--secs', type=float, default=900)
ap.add_argument('--base', default='http://192.168.4.100')
a = ap.parse_args()


def get(p):
    return json.load(urllib.request.urlopen(a.base + p, timeout=4))


# Stopping it with kill (SIGTERM) or Ctrl-C saves what it has. A background job started from a
# script ignores Ctrl-C's signal, so SIGTERM is the way to stop one of those.
signal.signal(signal.SIGTERM, lambda *_: (_ for _ in ()).throw(KeyboardInterrupt()))
pts, start, odom, mp, shop, ts = [], [], [], [], [], []
n_pts, t0 = 0, time.time()
nan3 = [math.nan] * 3
try:
    while time.time() - t0 < a.secs:
        try:
            s0 = get('/api/state')
            s1 = get('/api/state')
            nav = get('/api/nav')
        except Exception:
            time.sleep(0.5)
            continue
        o0, o1 = s0.get('pose_odom'), s1.get('pose_odom')
        if o0 and o1 and s1.get('scan') and math.hypot(o1[0] - o0[0], o1[1] - o0[1]) < 0.005 \
                and abs(math.remainder(o1[2] - o0[2], 2 * math.pi)) < math.radians(0.5):
            q = np.asarray(s1['scan'], np.float32)
            start.append(n_pts); n_pts += len(q); pts.append(q)
            odom.append(o1); mp.append(s1.get('pose_map') or nan3); shop.append(nav.get('pose') or nan3); ts.append(time.time())
        time.sleep(0.25)
except KeyboardInterrupt:
    pass
finally:
    np.savez_compressed(a.out, pts=np.concatenate(pts) if pts else np.zeros((0, 2), np.float32), start=np.array(start),
                        odom=np.array(odom, float), map=np.array(mp, float), shop=np.array(shop, float), t=np.array(ts))
    print(f'{len(start)} sweeps, {n_pts} points -> {a.out}')
