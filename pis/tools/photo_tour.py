#!/usr/bin/env python3
"""Photograph the shop from stops spread over its open floor, for texturing the box model
(tools/shop_model.py -> tools/texture_model.py).

    uv run -q --with numpy --with opencv-python-headless pis/tools/photo_tour.py OUTDIR [--spacing 0.8] [--views 8]

Stops: cells of open floor inside the garage, at least --clear m from every box of
slam/shop_model/model.json and inside the navigator's allowed area, --spacing apart, visited in
nearest-first order with the navigator (POST /api/nav/goto). At each stop the robot turns to
--views headings evenly round the circle (POST /api/nav/turn) and at each, standing still (the
shop pose the same before and after the grab), saves the forward colour frame
(/api/frame/color.jpg, 1280x720, turned 180 deg for viewing) as OUTDIR/SSS_VV.jpg and a line in
OUTDIR/index.jsonl with the pose. A stop the navigator cannot reach is photographed from wherever
it stopped (the pose is what counts). Stops at 10.9 V. Switches the garage lights on when a
frame is dark.
"""
import argparse, json, math, sys, time, urllib.request
from pathlib import Path

import cv2, numpy as np

HERE = Path(__file__).resolve().parent
B = 'http://golem.home'


def get(path, raw=False, timeout=8, tries=4):
    for k in range(tries):
        try:
            with urllib.request.urlopen(B + path, timeout=timeout) as r:
                return r.read() if raw else json.load(r)
        except (OSError, ValueError):
            if k == tries - 1:
                raise
            time.sleep(1.0)


def post(path, body):
    r = urllib.request.Request(B + path, json.dumps(body).encode(), {'Content-Type': 'application/json'})
    with urllib.request.urlopen(r, timeout=8) as f:
        return json.load(f)


def wait_nav(t=90):
    t0 = time.time()
    while time.time() - t0 < t:
        time.sleep(0.8)
        n = get('/api/nav')
        if n['state'] in ('idle', 'arrived', 'failed'):
            return n
    post('/api/nav/stop', {})
    return get('/api/nav')


def stops(spacing, clear, allowed_file=None):
    m = json.load(open(HERE.parent / 'slam' / 'shop_model' / 'model.json'))
    res, x0, y0 = 0.02, -4.5, -4.0
    nx, ny = int(9.0 / res), int(8.0 / res)
    free = np.zeros((ny, nx), np.uint8)
    rc = lambda c: np.array([[(q[0] - x0) / res, (q[1] - y0) / res] for q in c]).round().astype(np.int32)
    cv2.fillPoly(free, [rc(m['garage_outline'])], 1)
    for b in m['boxes']:
        cv2.fillPoly(free, [rc(b['corners'])], 0)
    d = cv2.distanceTransform(free, cv2.DIST_L2, 5) * res
    if allowed_file and Path(allowed_file).exists():
        z = np.load(allowed_file)['allowed']                    # navigator grid: rows y from -4.4, cols x from -4.0, 1 cm
        yy, xx = np.mgrid[0:ny, 0:nx]
        gx, gy = x0 + (xx + 0.5) * res, y0 + (yy + 0.5) * res
        r, c = ((gy + 4.4) / 0.01).astype(int), ((gx + 4.0) / 0.01).astype(int)
        ok = (r >= 0) & (r < z.shape[0]) & (c >= 0) & (c < z.shape[1])
        al = np.zeros_like(ok); al[ok] = z[r[ok], c[ok]]
        d[~al] = 0
    pts = []
    for gx in np.arange(x0 + spacing / 2, x0 + nx * res, spacing):
        for gy in np.arange(y0 + spacing / 2, y0 + ny * res, spacing):
            # the clearest cell within half a spacing of the grid point
            c0, r0 = int((gx - x0) / res), int((gy - y0) / res); h = int(spacing / 2 / res)
            win = d[max(0, r0 - h):r0 + h, max(0, c0 - h):c0 + h]
            if win.size and win.max() >= clear:
                rr, cc = np.unravel_index(np.argmax(win), win.shape)
                q = (float(x0 + (max(0, c0 - h) + cc + 0.5) * res), float(y0 + (max(0, r0 - h) + rr + 0.5) * res))
                if all(math.dist(q, p) > 0.45 for p in pts):      # neighbours often pick the same clear cell
                    pts.append(q)
    return pts


def order(pts, start):
    left, out, at = list(pts), [], start
    while left:
        j = min(range(len(left)), key=lambda i: math.dist(left[i], at))
        at = left.pop(j); out.append(at)
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('out'); ap.add_argument('--spacing', type=float, default=0.8)
    ap.add_argument('--clear', type=float, default=0.40); ap.add_argument('--views', type=int, default=8)
    ap.add_argument('--allowed', default=None, help="the navigator's allowed.npz (copy), to keep stops where it may go")
    ap.add_argument('--first', type=int, default=0, help='skip stops before this one (to carry on)')
    a = ap.parse_args()
    out = Path(a.out); out.mkdir(parents=True, exist_ok=True)
    here = get('/api/nav')['pose']
    route = order(stops(a.spacing, a.clear, a.allowed), here[:2])
    (out / 'stops.json').write_text(json.dumps([[round(x, 3), round(y, 3)] for x, y in route]))
    print(len(route), 'stops', flush=True)
    idx = open(out / 'index.jsonl', 'a')
    for s, (x, y) in enumerate(route):
        if s < a.first:
            continue
        mv = get('/drive/status.json')['battery_mv']
        if mv < 10900:
            print('battery %.2f V: stopping' % (mv / 1000), flush=True); break
        post('/api/nav/goto', {'points': [[x, y]], 'vmax': 0.3}); n = wait_nav()
        print('stop %d/%d (%.2f, %.2f): %s %s, at %s, %.2f V' % (s, len(route), x, y, n['state'], n['note'][:40],
              [round(v, 2) for v in n['pose']], mv / 1000), flush=True)
        for v in range(a.views):
            want = math.radians(360.0 * v / a.views)
            for _ in range(2):
                d = math.degrees(math.remainder(want - get('/api/nav')['pose'][2], 2 * math.pi))
                if abs(d) < 3:
                    break
                post('/api/nav/turn', {'deg': d}); wait_nav(30)
            for k in range(4):
                time.sleep(1.0)
                p0 = get('/api/nav')['pose']; jpg = get('/api/frame/color.jpg', raw=True); p1 = get('/api/nav')['pose']
                if p0 and p1 and math.hypot(p1[0] - p0[0], p1[1] - p0[1]) < 0.005 and abs(math.remainder(p1[2] - p0[2], 2 * math.pi)) < math.radians(0.3):
                    break
            img = cv2.imdecode(np.frombuffer(jpg, np.uint8), cv2.IMREAD_GRAYSCALE)
            if img is not None and img.mean() < 45:
                try:
                    urllib.request.urlopen('http://garage_lights.home/rpc/Switch.Set?id=0&on=true', timeout=5).read()
                    print('  dark frame: lights on', flush=True); time.sleep(2)
                    p0 = get('/api/nav')['pose']; jpg = get('/api/frame/color.jpg', raw=True); p1 = get('/api/nav')['pose']
                except OSError:
                    pass
            name = '%03d_%02d.jpg' % (s, v)
            (out / name).write_bytes(jpg)
            idx.write(json.dumps({'file': name, 'stop': s, 'view': v, 'pose': p1, 'pose_before': p0, 't': round(time.time(), 2),
                                  'still': bool(math.hypot(p1[0] - p0[0], p1[1] - p0[1]) < 0.005)}) + '\n'); idx.flush()
    print('done', flush=True)


if __name__ == '__main__':
    main()
