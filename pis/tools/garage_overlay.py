#!/usr/bin/env python3
"""The existing garage drawing (walls, doors, windows, the benches and tables Eric measured) laid
over the robot's lidar map of the shop, south up and west right.

    uv run --with numpy --with opencv-python-headless pis/tools/garage_overlay.py [LIDAR.npz] [OUT_PREFIX]

Drawing: pis/slam/garage_existing.json, dumped from the garage CAD project
(/Volumes/GalaProj/proj/CAD/garage), inches, X east, Y north, origin the garage's outside SW corner.
Only the existing shell is drawn (the old north wall with its 165 in. door, the old west wall);
the renovation's pop-outs, Tormach and chest do not exist yet. Pieces Eric confirmed in place
(2026-12-03) are solid; lathe, Husky and D1 are dashed (positions not confirmed).

Fit: shop x = a + Y*k*cos(th) ..., i.e. the drawing is turned by th and shifted (no scale) so that
the edges of the confirmed free-standing pieces (wood + metal tables, saw, the fronts of GF-C1-C3,
bench and laundry) land on lidar hits. Grid search on (th, a, b), then reported.
LIDAR.npz: a gridmap lidar snapshot ('hit', 'passed'; 1 cm, X0 -4.0, Y0 -4.4, rows y, cols x).
"""
import json, math, sys
from pathlib import Path

import cv2, numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from datums_map import MARKS, EW0, NS0        # noqa: E402

IN = 0.0254
G = json.load(open(HERE.parent / 'slam' / 'garage_existing.json'))
SNAP = sorted((HERE.parent / 'slam' / 'gridmap' / 'snapshots').glob('*_lidar.npz'))[-1]
GX0, GY0, GR = -4.0, -4.4, 0.01               # the snapshot grid


def to_shop(P, a, b, th):
    """Garage inches (X east, Y north) -> shop m (x north, y west), turned th rad about the origin."""
    P = np.asarray(P, float) * IN
    n, w = P[..., 1], -P[..., 0]              # north, west
    c, s = math.cos(th), math.sin(th)
    return np.stack([a + c * n - s * w, b + s * n + c * w], -1)


def edges(items):
    """Sample points (inches) along the edges the lidar should see."""
    pts = []
    def seg(p, q, n=None):
        p, q = np.array(p, float), np.array(q, float)
        n = n or max(2, int(np.hypot(*(q - p)) / 1.0))
        pts.extend(p + (q - p) * t for t in np.linspace(0, 1, n))
    it = G['items']
    x0, x1, y0, y1 = it['WOOD'][0], it['METAL'][1], it['WOOD'][2], it['WOOD'][3]   # the two tables as one block
    for p, q in (((x0, y0), (x1, y0)), ((x0, y1), (x1, y1)), ((x0, y0), (x0, y1)), ((x1, y0), (x1, y1))):
        seg(p, q)
    x0, x1, y0, y1 = it['SAW']
    seg((x0, y0), (x1, y0)); seg((x0, y0), (x0, y1)); seg((x1, y0), (x1, y1))
    for k in ('GF-C1', 'GF-C2', 'GF-C3'):
        x0, x1, y0, y1 = it[k]
        seg((x0, y0 + 2), (x0, y1 - 2))
    x0, x1, y0, y1 = it['WELD']
    for p, q in (((x0, y0), (x1, y0)), ((x0, y1), (x1, y1)), ((x0, y0), (x0, y1)), ((x1, y0), (x1, y1))):
        seg(p, q)
    # inside wall faces where the lidar can see them (not behind benches and cabinets), twice over:
    # the walls carry the turn
    Wd, L, T = G['W'], G['L'], G['T']
    xw, xe, yn = T['west'], Wd - T['east'], L - T['north']
    for _ in range(2):
        seg((xw + 10, yn), (xe - 10, yn))                       # north (the closed door included)
        seg((xw, 40), (xw, yn - 10))                            # west, north of the bench
        seg((xe, 205), (xe, yn - 10)); seg((xe, 38), (xe, 54))  # east, either side of GF-C1-C3
    for k in ('B-S', 'LAUNDRY'):
        x0, x1, y0, y1 = it[k]
        seg((x0 + 2, y1), (x1 - 2, y1))
    return np.array(pts)


def main():
    snap = Path(sys.argv[1]) if len(sys.argv) > 1 else SNAP
    out = sys.argv[2] if len(sys.argv) > 2 else str(HERE.parent / 'scratch' / 'garage' / 'garage_overlay')
    Path(out).parent.mkdir(parents=True, exist_ok=True)
    z = np.load(snap); hit, pas = z['hit'].astype(np.float32), z['passed'].astype(np.float32)
    solid = ((hit >= 8) & (hit > pas)).astype(np.uint8)
    dist = cv2.distanceTransform(1 - solid, cv2.DIST_L2, 5) * GR      # m to the nearest hit
    E = edges(G['items'])

    def cost(a, b, th):
        p = to_shop(E, a, b, th)
        r = np.clip(((p[:, 1] - GY0) / GR).astype(int), 0, dist.shape[0] - 1)
        c = np.clip(((p[:, 0] - GX0) / GR).astype(int), 0, dist.shape[1] - 1)
        return float(np.mean(np.minimum(dist[r, c], 0.25) ** 2))

    # The turn comes from the walls: straight lines fitted to the lidar's north wall and west wall
    # (and the GF-C fronts and the tables' north edge, which run the same ways); the map's own
    # out-of-square shows as the difference between the east-west and north-south lines.
    iy, ix = np.nonzero(solid); px, py = GX0 + ix * GR, GY0 + iy * GR
    def slope(m, along_x):
        u, v = (px[m], py[m]) if along_x else (py[m], px[m])
        k, c0 = np.polyfit(u, v, 1); keep = np.abs(v - k * u - c0) < 0.03
        return math.atan(np.polyfit(u[keep], v[keep], 1)[0])
    ew = [-slope((px > 2.38) & (px < 2.65) & (py > -2.3) & (py < 1.9), False),        # north wall
          -slope((px > -1.45) & (px < -1.25) & (py > -1.3) & (py < 1.1), False)]      # tables' north edge
    ns = [slope((py > 2.1) & (py < 2.4) & (px > -1.0) & (px < 0.6), True),            # west wall line
          slope((py > -2.55) & (py < -2.35) & (px > -2.5) & (px < 1.0), True)]        # GF-C fronts
    th_w = float(np.mean(ew + ns))
    print('walls: east-west lines turned %s deg, north-south lines %s deg; map out of square by %.2f deg'
          % (', '.join('%+.2f' % math.degrees(v) for v in ew), ', '.join('%+.2f' % math.degrees(v) for v in ns),
             math.degrees(np.mean(ew) - np.mean(ns))))
    best = (9e9, -4.04, 2.92, th_w)       # start: tables and GF-C fronts read off the map by eye
    for span, step, tspan, tstep in ((0.4, 0.04, 0, 1.0), (0.06, 0.01, 0, 0.2), (0.012, 0.003, 0, 0.05)):
        _, a0, b0, t0 = best
        for th in np.radians(np.arange(-tspan, tspan + 1e-9, tstep)) + t0:
            for a in np.arange(a0 - span, a0 + span + 1e-9, step):
                for b in np.arange(b0 - span, b0 + span + 1e-9, step):
                    c = cost(a, b, th)
                    if c < best[0]:
                        best = (c, a, b, th)
    c, a, b, th = best
    p = to_shop(E, a, b, th)
    r = ((p[:, 1] - GY0) / GR).astype(int); cc = ((p[:, 0] - GX0) / GR).astype(int)
    d = dist[np.clip(r, 0, dist.shape[0] - 1), np.clip(cc, 0, dist.shape[1] - 1)]
    print('fit: garage SW outside corner at shop (%.3f, %.3f), turned %+.2f deg; edge points: median %.3f m '
          'from a lidar hit, %d%% within 5 cm' % (a, b, math.degrees(th), np.median(d), 100 * np.mean(d < 0.05)))

    # ── picture ──
    PX = 100; x0, x1, y0, y1 = -4.4, 3.2, -4.0, 3.6
    H, W = int((x1 - x0) * PX), int((y1 - y0) * PX)
    g = np.full(hit.shape, 120, np.float32); g[pas > 0] = 238
    dark = np.clip(hit / 12, 0, 1) * (hit > pas * 0.3); g = g * (1 - dark) + 25 * dark
    # canvas (row = (x - x0) PX, col = (y - y0) PX) <- grid (row = (y - GY0)/GR, col = (x - GX0)/GR)
    M = np.array([[0, 1 / (PX * GR), (x0 - GX0) / GR], [1 / (PX * GR), 0, (y0 - GY0) / GR]], np.float32)
    base = cv2.warpAffine(g, M, (W, H), flags=cv2.INTER_NEAREST | cv2.WARP_INVERSE_MAP, borderValue=120)
    img = cv2.cvtColor(np.clip(base, 0, 255).astype(np.uint8), cv2.COLOR_GRAY2BGR)
    cv = lambda q: (int(round((q[1] - y0) * PX)), int(round((q[0] - x0) * PX)))
    for gx in range(int(np.ceil(x0)), int(x1) + 1):
        cv2.line(img, cv((gx, y0)), cv((gx, y1)), (200, 225, 200), 1)
        cv2.putText(img, 'x %d' % gx, (3, cv((gx, 0))[1] - 3), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (90, 130, 90), 1)
    for gy in range(int(np.ceil(y0)), int(y1) + 1):
        cv2.line(img, cv((x0, gy)), cv((x1, gy)), (200, 225, 200), 1)
        cv2.putText(img, 'y %d' % gy, (cv((0, gy))[0] + 3, 13), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (90, 130, 90), 1)
    ov = img.copy()
    S = lambda pts: np.array([cv(q) for q in to_shop(pts, a, b, th)], np.int32)
    # walls: outer outline minus inner outline, then cut the openings
    Wd, L, T = G['W'], G['L'], G['T']
    wall = np.zeros((H, W), np.uint8)
    cv2.fillPoly(wall, [S([(0, 0), (Wd, 0), (Wd, L), (0, L)])], 255)
    cv2.fillPoly(wall, [S([(T['west'], T['south']), (Wd - T['east'], T['south']), (Wd - T['east'], L - T['north']), (T['west'], L - T['north'])])], 0)
    glass = []
    for side, ops in G['openings'].items():
        for s0, s1, sill, head in ops:
            if side in ('south', 'north'):
                yy = (-2, T['south'] + 2) if side == 'south' else (L - T['north'] - 2, L + 2)
                poly = [(s0, yy[0]), (s1, yy[0]), (s1, yy[1]), (s0, yy[1])]
            else:
                xx = (-2, T['west'] + 2) if side == 'west' else (Wd - T['east'] - 2, Wd + 2)
                poly = [(xx[0], s0), (xx[1], s0), (xx[1], s1), (xx[0], s1)]
            if sill > 0:
                glass.append(poly)
            else:
                cv2.fillPoly(wall, [S(poly)], 0)
    ov[wall > 0] = (70, 110, 200)                      # walls, BGR orange-brown
    for poly in glass:
        cv2.fillPoly(ov, [S(poly)], (230, 200, 120))   # windows (sill 48 in.: the lidar sees through)
    img = cv2.addWeighted(ov, 0.55, img, 0.45, 0)
    conf = set(G['confirmed_by_eric_2026_12_03'])
    names = {'WOOD': 'wood table', 'METAL': 'metal table', 'SAW': 'saw/router', 'SIDE': 'side table',
             'B-S': 'south bench', 'LAUNDRY': 'laundry', 'WELD': 'welding table', 'LATHE': 'lathe?', 'HUSKY': 'Husky?', 'D1': 'RF-30?'}
    for n, (X0_, X1_, Y0_, Y1_) in G['items'].items():
        if n == 'D1-T':
            continue
        poly = S([(X0_, Y0_), (X1_, Y0_), (X1_, Y1_), (X0_, Y1_)])
        if n in conf:
            cv2.polylines(img, [poly], True, (0, 140, 255), 2, cv2.LINE_AA)
            col = (0, 90, 200)
        else:
            for i in range(4):
                p0, p1 = poly[i], poly[(i + 1) % 4]
                for t in np.arange(0, 1, 0.1):
                    cv2.line(img, tuple((p0 + (p1 - p0) * t).astype(int)), tuple((p0 + (p1 - p0) * (t + 0.05)).astype(int)), (150, 150, 150), 2)
            col = (120, 120, 120)
        cxy = poly.mean(axis=0).astype(int)
        lab = names.get(n, n)
        (tw, _), _ = cv2.getTextSize(lab, cv2.FONT_HERSHEY_SIMPLEX, 0.45, 1)
        cv2.putText(img, lab, (cxy[0] - tw // 2, cxy[1] + 5), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 3)
        cv2.putText(img, lab, (cxy[0] - tw // 2, cxy[1] + 5), cv2.FONT_HERSHEY_SIMPLEX, 0.45, col, 1)
    # Eric's datums inside this window
    cv2.line(img, cv((x0, EW0)), cv((x1, EW0)), (0, 170, 240), 1)
    cv2.line(img, cv((NS0, y0)), cv((NS0, y1)), (0, 170, 240), 1)
    for lab, mx, my, kind, _ in MARKS:
        if x0 < mx < x1 and y0 < my < y1:
            q = cv((mx, my))
            cv2.rectangle(img, (q[0] - 6, q[1] - 6), (q[0] + 6, q[1] + 6), (40, 40, 200) if kind == 'tag' else (150, 0, 150), -1)
            cv2.putText(img, lab, (q[0] + 9, q[1] - 6), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (40, 40, 200), 1)
    cx, cy = W - 50, 55
    cv2.arrowedLine(img, (cx, cy - 28), (cx, cy + 28), (40, 40, 220), 2, tipLength=0.25)
    cv2.putText(img, 'S', (cx - 5, cy - 33), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (40, 40, 40), 2)
    cv2.putText(img, 'N', (cx - 5, cy + 47), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (40, 40, 40), 2)
    cv2.putText(img, 'W ->', (cx - 70, cy + 5), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (40, 40, 40), 1)
    txt = ['Existing garage (CAD, brown walls, blue windows) on the lidar map (%s). South up, west right, 1 m grid.' % snap.stem,
           'Orange: pieces Eric confirmed in place. Grey dashed: not confirmed. Red squares: his taped tags. Fit: turn %+.2f deg, '
           'SW corner at (%.2f, %.2f).' % (math.degrees(th), a, b)]
    for i, t in enumerate(txt):
        cv2.putText(img, t, (8, H - 28 + 16 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (20, 20, 20), 1)
    cv2.imwrite(out + '.png', img)
    json.dump({'snapshot': str(snap), 'sw_corner_shop': [a, b], 'turn_deg': math.degrees(th),
               'edge_median_m': float(np.median(d)), 'edge_within_5cm': float(np.mean(d < 0.05))},
              open(out + '.json', 'w'), indent=1)
    print('picture', out + '.png')


if __name__ == '__main__':
    main()
