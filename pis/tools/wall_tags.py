#!/usr/bin/env python3
"""Survey the upright AprilTags (25h9, 155 mm) with the robot's forward colour camera.

    uv run --with numpy --with opencv-python-headless pis/tools/wall_tags.py OUT.jsonl [--secs 600]

While the robot stands still (its shop pose unchanged across the grab), fetch /api/frame/color.jpg
(1280x720), find 25h9 tags, solve each one's pose from its size (155 mm, Eric) with the camera's
own calibration (pis/slam/forwardcam_info.json), carry it into base_link and then into the shop
frame with the robot's pose. Writes one JSON line per sighting; prints each tag's mean position.
Positions in the site grid: west = shop y + 0.765, north = shop x - 2.5 (pis/slam/datums.md).
"""
import argparse, json, math, time, urllib.request
from pathlib import Path
import cv2, cv2.aruco as A, numpy as np

INFO = json.load(open(Path(__file__).resolve().parent.parent / 'slam' / 'forwardcam_info.json'))
K, D = np.array(INFO['K']), np.array(INFO['D'])
W, H = INFO['width'], INFO['height']
x, y, z, w = INFO['base_to_optical_q_xyzw']
R_BO = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                 [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                 [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
T_BO = np.array(INFO['base_to_optical_t'])
S = 0.155
OBJ = np.array([[-S / 2, S / 2, 0], [S / 2, S / 2, 0], [S / 2, -S / 2, 0], [-S / 2, -S / 2, 0]], np.float32)
DET = A.ArucoDetector(A.getPredefinedDictionary(A.DICT_APRILTAG_25h9), A.DetectorParameters())


def get(u, raw=False):
    with urllib.request.urlopen(u, timeout=6) as r:
        return r.read() if raw else json.load(r)


def sightings(img, pose):
    g = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    corners, ids, _ = DET.detectMarkers(g)
    out = []
    if ids is None:
        return out
    for c, i in zip(corners, ids.ravel()):
        p = c.reshape(-1, 2).astype(np.float64)
        if INFO['view_flipped']:
            p = np.c_[W - 1 - p[:, 0], H - 1 - p[:, 1]]
        ok, rv, tv = cv2.solvePnP(OBJ, p, K, D, flags=cv2.SOLVEPNP_IPPE_SQUARE)
        if not ok:
            continue
        b = R_BO @ tv.ravel() + T_BO                       # tag centre in base_link
        Rt = R_BO @ cv2.Rodrigues(rv)[0]                    # tag axes in base_link; its normal is -z of the tag... 
        n = Rt[:, 2]
        X, Y, th = pose
        sx, sy = X + math.cos(th) * b[0] - math.sin(th) * b[1], Y + math.sin(th) * b[0] + math.cos(th) * b[1]
        facing = math.degrees(math.atan2(-(math.sin(th) * n[0] + math.cos(th) * n[1]), -(math.cos(th) * n[0] - math.sin(th) * n[1])))
        side = float(np.mean([np.linalg.norm(c.reshape(-1, 2)[k] - c.reshape(-1, 2)[(k + 1) % 4]) for k in range(4)]))
        out.append({'id': int(i), 'shop': [round(sx, 3), round(sy, 3)], 'height_m': round(float(b[2]), 3),
                    'range_m': round(float(np.linalg.norm(tv)), 3), 'side_px': round(side, 1), 'facing_deg': round(facing, 1),
                    'west_m': round(sy + 0.765, 3), 'north_m': round(sx - 2.5, 3)})
    return out


def main():
    ap = argparse.ArgumentParser(); ap.add_argument('out'); ap.add_argument('--secs', type=float, default=600)
    ap.add_argument('--base', default='http://192.168.4.100'); a = ap.parse_args()
    seen, t0 = {}, time.time()
    with open(a.out, 'a') as f:
        while time.time() - t0 < a.secs:
            try:
                p0 = get(a.base + '/api/nav')['pose']; jpg = get(a.base + '/api/frame/color.jpg', raw=True); p1 = get(a.base + '/api/nav')['pose']
            except Exception:
                time.sleep(1); continue
            if not (p0 and p1) or math.hypot(p1[0] - p0[0], p1[1] - p0[1]) > 0.005 or abs(math.remainder(p1[2] - p0[2], 2 * math.pi)) > math.radians(0.3):
                time.sleep(0.3); continue
            img = cv2.imdecode(np.frombuffer(jpg, np.uint8), cv2.IMREAD_COLOR)
            for s_ in sightings(img, p1):
                s_.update(t=round(time.time(), 2), pose=p1)
                f.write(json.dumps(s_) + '\n'); f.flush()
                seen.setdefault(s_['id'], []).append(s_)
            time.sleep(0.5)
    for i, v in sorted(seen.items()):
        m = np.mean([s_['shop'] for s_ in v], axis=0)
        print('tag %d: %d sightings, shop (%.3f, %.3f), site %.2f m west, %.2f m north, height %.2f m' % (i, len(v), m[0], m[1], m[1] + 0.765, m[0] - 2.5, np.mean([s_['height_m'] for s_ in v])))


if __name__ == '__main__':
    main()
