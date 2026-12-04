#!/usr/bin/env python3
"""Where a faint straight chalk line under the floor camera is, in the shop frame.

    uv run -q --with numpy --with opencv-python-headless pis/tools/chalk_fit.py [--frames 3] [--near 0.3]

The robot stands with the line running roughly up the picture. In each row of a fresh full-size
floor frame, the brightest narrow ridge (the row less its own wide blur) within --near m of the
picture's centreline is the line; those pixels go onto the floor with the floor camera's
calibration (tools/cross_find.to_floor), then into the shop frame with the navigator's pose, and a
straight line is fitted through them (iteratively, dropping points over 1.5 cm off). Prints the
line's direction and its y at the robot's x (for a line along shop x) and the fit's rms.
"""
import argparse, json, math, sys, time, urllib.request
from pathlib import Path
import cv2, numpy as np
HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE)); import cross_find   # noqa: E402
B = 'http://golem.home'
g = lambda p: urllib.request.urlopen(B + p, timeout=8).read()


def fresh():
    f0 = json.loads(g('/tags/tags.json'))['frame']
    while json.loads(g('/tags/tags.json'))['frame'] < f0 + 2:
        time.sleep(0.2)
    return cv2.imdecode(np.frombuffer(g('/tags/full.jpg'), np.uint8), cv2.IMREAD_GRAYSCALE), json.loads(g('/api/nav'))['pose']


def ridge_points(gray, near_px):
    h, w = gray.shape
    f = cv2.GaussianBlur(gray.astype(np.float32), (0, 0), 3)
    hp = f - cv2.GaussianBlur(f, (0, 0), 25)
    pts = []
    for r in range(int(h * 0.05), int(h * 0.72), 6):
        lo, hi = int(w / 2 - near_px), int(w / 2 + near_px)
        row = hp[r, lo:hi]; c = int(np.argmax(row))
        if row[c] > 3 * np.std(row):
            pts.append((lo + c, r))
    return np.array(pts, float)


def main():
    ap = argparse.ArgumentParser(); ap.add_argument('--frames', type=int, default=3)
    ap.add_argument('--near', type=float, default=0.35, help='search this fraction of the width either side of centre')
    a = ap.parse_args()
    allp = []
    for _ in range(a.frames):
        gray, (X, Y, th) = fresh()
        px = ridge_points(gray, a.near * gray.shape[1])
        if len(px) < 8:
            continue
        # RANSAC in the picture: the line runs up it, col = c0 + k * row; keep points within 8 px
        rng = np.random.default_rng(0); best = None
        for _ in range(400):
            i, j = rng.choice(len(px), 2, replace=False)
            if px[i, 1] == px[j, 1]:
                continue
            k = (px[j, 0] - px[i, 0]) / (px[j, 1] - px[i, 1])
            if abs(k) > 0.6:
                continue
            inl = np.abs(px[:, 0] - (px[i, 0] + k * (px[:, 1] - px[i, 1]))) < 8
            if best is None or inl.sum() > best.sum():
                best = inl
        if best is None or best.sum() < 8:
            continue
        px = px[best]
        fl = cross_find.to_floor(px)                      # [ahead, left] m
        c, s = math.cos(th), math.sin(th)
        allp.append(np.c_[X + c * fl[:, 0] - s * fl[:, 1], Y + s * fl[:, 0] + c * fl[:, 1]])
    if not allp:
        print('no line found'); sys.exit(1)
    P = np.vstack(allp); keep = np.ones(len(P), bool)
    for _ in range(5):
        Q = P[keep]; m = Q.mean(0); u, sv, vt = np.linalg.svd(Q - m); d = vt[0]; n = np.array([-d[1], d[0]])
        res = (P - m) @ n; keep = np.abs(res) < max(0.015, 2.5 * np.std(res[keep]))
    ang = math.degrees(math.atan2(d[1], d[0])) % 180
    y_at = m[1] + (X - m[0]) * d[1] / d[0] if abs(d[0]) > 0.5 else float('nan')
    print(json.dumps({'pose': [round(X, 3), round(Y, 3), round(th, 3)], 'points': int(keep.sum()), 'of': len(P),
                      'angle_deg_from_x': round(ang if ang < 90 else ang - 180, 2), 'y_at_robot_x': round(float(y_at), 4),
                      'mid': [round(v, 4) for v in m], 'rms_m': round(float(np.std(res[keep])), 4)}))


if __name__ == '__main__':
    main()
