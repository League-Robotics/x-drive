#!/usr/bin/env python3
"""The golden map: Eric's taped marks (pis/slam/datums.md) and nothing measured by the robot.

    uv run --with numpy --with opencv-python-headless pis/tools/datums_map.py [OUT.png]

Draws, in the shop frame (x north, y west, m), south up and west right like the web page, 1 m grid:
the two zero lines (east-west zero: the chalk line, shop y = -0.765; north-south zero: the yard
door threshold, shop x = 2.667 (outer face of the north wall), carried west along the outside of the shop's north wall), the
origin (tag 2), the upright 25h9 tags with the way they face where Eric gave it, the 36h11 floor
tag 14, and the white dots. Every label gives the site grid (feet and inches west of the origin,
and north/south of the threshold) and the shop frame. Robot-measured marks are fitted to this.
"""
import sys
from pathlib import Path

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent
OUT = Path(sys.argv[1]) if len(sys.argv) > 1 else HERE.parent / 'slam' / 'datums_map.png'

# North-south zero: the yard door threshold, which is the OUTER face of the shop's north wall (Eric,
# 2026-12-03); shop x from the garage drawing as fitted to the lidar (scratch/garage/garage_overlay.json,
# outer north face at the door). Was 2.5 until 2026-12-03, which is the wall's inner face: 6.6 in. south.
EW0, NS0 = -0.765, 2.667        # shop y of the east-west zero, shop x of the north-south zero
FT = 0.3048


def site(x, y):
    """Shop (x, y) -> text in the site grid, feet and inches."""
    def fi(m):
        inch = round(abs(m) / FT * 12)
        return "%d' %d\"" % (inch // 12, inch % 12)
    w, n = y - EW0, x - NS0
    ns = '' if abs(n) < 0.005 else ', %s %s' % (fi(n), 'N' if n > 0 else 'S')
    return '%s W%s' % (fi(w), ns)


# (label, shop x, shop y, kind, facing: 'N', 'S', 'E', 'W' or None)
MARKS = [
    ('tag 2 (origin)', NS0, -0.765, 'tag', None),
    ('tag 3', NS0, 2.029, 'tag', 'N'),
    ('tag 4', NS0, 10.640, 'tag', None),
    ('tag 5', NS0 - 3.861, -0.028, 'tag', 'N'),     # 12' 8" south of the threshold
    ('tag 6', NS0 - 3.505, 2.283, 'tag', None),     # 11' 6" south; north-south tag, faces east or west
    ('tag 7', NS0 - 5.715, 1.724, 'tag', 'N'),      # 18' 9" south ("about")
    ('dot 1', NS0, 4.518, 'dot', None),
    ('dot 2', NS0, 6.906, 'dot', None),
    ('dot 3', NS0, 9.065, 'dot', None),
]


def main():
    PX = 70
    x0, x1, y0, y1 = -4.5, 4.0, -2.5, 13.5
    H, W = int((x1 - x0) * PX), int((y1 - y0) * PX)
    img = np.full((H, W, 3), 250, np.uint8)
    cv = lambda x, y: (int(round((y - y0) * PX)), int(round((x - x0) * PX)))     # row grows north: south up
    for gx in range(int(np.ceil(x0)), int(x1) + 1):
        cv2.line(img, cv(gx, y0), cv(gx, y1), (225, 215, 205), 1)
        cv2.putText(img, 'x %d' % gx, (4, cv(gx, y0)[1] - 3), cv2.FONT_HERSHEY_SIMPLEX, 0.38, (160, 150, 140), 1)
    for gy in range(int(np.ceil(y0)), int(y1) + 1):
        cv2.line(img, cv(x0, gy), cv(x1, gy), (225, 215, 205), 1)
        cv2.putText(img, 'y %d' % gy, (cv(x0, gy)[0] + 3, 14), cv2.FONT_HERSHEY_SIMPLEX, 0.38, (160, 150, 140), 1)
    # zero lines
    cv2.line(img, cv(x0, EW0), cv(x1, EW0), (0, 120, 240), 2)
    cv2.putText(img, 'east-west zero: chalk line, shop y = -0.765', (cv(x0, EW0)[0] + 6, cv(-4.2, EW0)[1]),
                cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 100, 220), 1)
    cv2.line(img, cv(NS0, y0), cv(NS0, y1), (0, 120, 240), 2)
    cv2.putText(img, 'north-south zero: yard door threshold, shop x = %.3f' % NS0, (cv(NS0, 3.0)[0], cv(NS0, 3.0)[1] + 18),
                cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 100, 220), 1)
    for lab, x, y, kind, facing in MARKS:
        p = cv(x, y)
        if kind == 'dot':
            cv2.circle(img, p, 8, (40, 40, 40), 2); cv2.circle(img, p, 6, (255, 255, 255), -1)
            col = (40, 40, 40)
        elif kind == 'floortag':
            cv2.rectangle(img, (p[0] - 7, p[1] - 7), (p[0] + 7, p[1] + 7), (150, 0, 150), -1); col = (150, 0, 150)
        else:
            cv2.rectangle(img, (p[0] - 8, p[1] - 8), (p[0] + 8, p[1] + 8), (30, 30, 200), -1); col = (30, 30, 200)
            if facing:
                d = {'N': (1, 0), 'S': (-1, 0), 'W': (0, 1), 'E': (0, -1)}[facing]
                cv2.arrowedLine(img, p, cv(x + 0.5 * d[0], y + 0.5 * d[1]), col, 2, tipLength=0.35)
        cv2.putText(img, lab, (p[0] + 12, p[1] - 6), cv2.FONT_HERSHEY_SIMPLEX, 0.5, col, 1)
        cv2.putText(img, '%s  (%.2f, %.2f)' % (site(x, y), x, y), (p[0] + 12, p[1] + 12), cv2.FONT_HERSHEY_SIMPLEX, 0.38, (90, 90, 90), 1)
    # compass: south up, west right
    cx, cy = W - 70, 90
    cv2.circle(img, (cx, cy), 40, (60, 60, 60), 1)
    cv2.arrowedLine(img, (cx, cy - 30), (cx, cy + 30), (40, 40, 220), 2, tipLength=0.25)
    for t, dx, dy in (('S', -5, -44), ('N', -5, 56), ('W', 46, 5), ('E', -60, 5)):
        cv2.putText(img, t, (cx + dx, cy + dy), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (40, 40, 40), 2)
    cv2.putText(img, "Eric's marks only (datums.md, tape, 2026-12-02). Shop frame m: x north, y west. Site grid: west of tag 2, north/south of the threshold. 1 m grid.",
                (10, H - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (60, 60, 60), 1)
    cv2.imwrite(str(OUT), img)
    print(OUT)


if __name__ == '__main__':
    main()
