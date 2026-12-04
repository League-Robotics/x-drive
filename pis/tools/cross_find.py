#!/usr/bin/env python3
"""Find Eric's white spray-painted crosses (the yard marks since 2026-12-03) in a floor-camera frame.

    uv run -q --with numpy --with opencv-python-headless pis/tools/cross_find.py FRAME.jpg [...]

The cross is two painted bars, several cm wide and tens of cm long, crossing at right angles, with
drips and specks round it. Steps: paint = pixels much brighter than the floor round them (frame less
a wide blur, against the frame's own median and spread), minus the robot's own parts; every paint
pixel carried onto the floor ([ahead, left] of the centre of rotation, metres) with the floor
camera's calibration (pis/slam/floorcam_cal.json, the same maths as golem_web/tag_camera.py); then
for each direction, the paint's profile across it: a bar shows as a tall narrow peak. The best
direction and the one at right angles to it give the two bars; their crossing is the centre.

find(img) -> None or {'centre_m': [ahead, left], 'angle_deg': first bar's direction (0 = ahead),
'peaks': [two bar strengths, paint pixels per cm], 'paint_frac', 'in_view': centre inside the frame}.
"""
import json, math, sys
from pathlib import Path

import cv2, numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / 'golem_web'))
from floor_lines import find_crosses    # noqa: E402

C = json.load(open(HERE.parent / 'slam' / 'floorcam_cal.json'))
K, DIST = np.array(C['K']), np.array(C['dist'])
N, D = np.array(C['floor_normal_cam']), C['floor_dist_m']
O, F, L = (np.array(C[k]) for k in ('robot_origin_cam', 'robot_fwd_cam', 'robot_left_cam'))


def to_floor(px):
    p = cv2.undistortPoints(np.asarray(px, np.float64).reshape(-1, 1, 2), K, DIST).reshape(-1, 2)
    ray = np.c_[p, np.ones(len(p))]
    q = ray * (D / (ray @ N))[:, None] - O
    return np.c_[q @ F, q @ L]


def find(img):
    """One cross in a BGR or grey frame (golem_web/floor_lines.find_crosses, the robot's own reader)."""
    gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY) if img.ndim == 3 else img
    r = find_crosses(gray, to_floor)
    return r[0] if r else None


def to_pixel(floor_pts):
    """Floor [ahead, left] (m) -> picture pixels, for drawing."""
    q = np.array([O + a * F + l * L for a, l in floor_pts])
    px, _ = cv2.projectPoints(q, np.zeros(3), np.zeros(3), K, DIST)
    return px.reshape(-1, 2)


def draw(img, r):
    if not r:
        return img
    c = np.array(r['centre_m']); out = img.copy()
    for ang in (r['angle_deg'], r['angle_deg'] + 90):
        t = np.array([math.cos(math.radians(ang)), math.sin(math.radians(ang))])
        # sampled, not two far endpoints: points outside the lens's view project wrongly
        p = to_pixel([c + s * t for s in np.linspace(-0.15, 0.15, 31)]).astype(np.int32)
        cv2.polylines(out, [p.reshape(-1, 1, 2)], False, (0, 0, 255), 4)
    p = to_pixel([c])[0].astype(int)
    cv2.circle(out, tuple(p), 14, (0, 255, 0), 4)
    return out


if __name__ == "__main__":
    for f in sys.argv[1:]:
        print(f, find(cv2.imread(f)))
