#!/usr/bin/env python3
"""The site map: the shop and the yard in one picture, in the shop frame, locked to Eric's marks.

    uv run -q --with numpy --with opencv-python-headless pis/tools/site_map.py \\
        --yard pis/scratch/run1203/yard_map1.json --crosses pis/scratch/run1203/crosses.jsonl \\
        --survey pis/scratch/run1203/survey.jsonl [--out pis/slam/site_map]

Drawn south up, west right, 1 m grid, compass rose (Eric reads it on the monitor on the shop's
south side).

  Shop:  the lidar count grid (the localiser's map, which agrees with the chalk line to 1 cm) and,
         over it, the existing garage drawing (pis/slam/garage_existing.json) placed by
         pis/tools/garage_overlay.py's fit (pis/scratch/garage/garage_overlay.json).
  Yard:  a SLAM map (pis/tools/map_grab.py JSON) outside the garage's outer walls. SLAM runs short and
         shifts on the patio, so its map frame is tied to the taped outdoor marks: a similarity
         (turn, shift, scale) fitted to tags 3, 4 and crosses 1-3 as the robot found them in the map
         frame, then a smooth local correction (each mark's leftover spread with a 1.5 m Gaussian)
         so the map passes through the marks (Eric, 2026-12-02: tie locally, never one rigid fit).
  Marks: rings = Eric's tape (pis/tools/datums_map.MARKS); filled = where the robot found them.
         Outside: the similarity alone (and leave-one-out: fitted without that mark). Inside: the
         lidar localiser's own shop pose, no fit. Ceiling tags: pis/slam/ceiling_tags.json.
Writes OUT.png and OUT.json (every mark: tape, found, off).
"""
import argparse, json, math, statistics as st, sys
from pathlib import Path

import cv2, numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from datums_map import MARKS, EW0, NS0          # noqa: E402
import garage_overlay as GO                     # noqa: E402

TAPE = {m[0].split(' (')[0].replace('dot', 'cross'): (m[1], m[2]) for m in MARKS}
OUTDOOR = ['tag 3', 'tag 4', 'cross 1', 'cross 2', 'cross 3']


def sim_fit(P, Q):
    P, Q = np.asarray(P, float), np.asarray(Q, float)
    pm, qm = P.mean(0), Q.mean(0)
    p, q = P - pm, Q - qm
    a = (p * q).sum(); b = (p[:, 0] * q[:, 1] - p[:, 1] * q[:, 0]).sum()
    th = math.atan2(b, a); s = math.hypot(a, b) / (p ** 2).sum()
    R = s * np.array([[math.cos(th), -math.sin(th)], [math.sin(th), math.cos(th)]])
    return lambda X: (np.asarray(X, float) - pm) @ R.T + qm, th, s


def wall_tags(paths):
    """Each upright tag's median position (map and shop frame) from survey_log sightings, near ones."""
    by = {}
    for p in paths:
        for l in open(p):
            d = json.loads(l)
            if d.get('kind') == 'wall':
                by.setdefault(d['id'], []).append(d)
    out = {}
    for k, v in by.items():
        near = [t for t in v if t['range_m'] < 2.5] or [t for t in v if t['range_m'] < 3.5] or v
        rec = {'n': len(near), 'range_m': round(min(t['range_m'] for t in near), 2),
               'height_m': round(st.median(t['height_m'] for t in near), 2)}
        for f in ('map', 'shop'):
            pts = [t[f] for t in near if t.get(f)]
            if pts:
                rec[f] = [round(st.median(p[0] for p in pts), 3), round(st.median(p[1] for p in pts), 3)]
        # inside (shop localiser good): only sightings taken from inside the shop's walls
        inside = [t for t in near if t.get('pose_shop') and t['pose_shop'][0] < 2.4]
        if inside:
            rec['shop_inside'] = [round(st.median(t['shop'][0] for t in inside), 3), round(st.median(t['shop'][1] for t in inside), 3)]
            rec['n_inside'] = len(inside)
        out[k] = rec
    return out

FT = 0.3048


def feet_grid(img, cv, x0, x1, y0, y1, k):
    """Feet grid from the site origin (tag 2, shop (NS0, EW0)): 1 ft lines, heavy every 5 ft, labelled
    in feet west (shop y) and north (shop x) of tag 2, as Eric's tape is."""
    K = lambda v: max(1, int(round(v * k)))
    H, W = img.shape[:2]
    for n in range(int(np.floor((x0 - NS0) / FT)), int(np.ceil((x1 - NS0) / FT)) + 1):
        r = cv((NS0 + n * FT, y0))[1]; heavy = n % 5 == 0
        cv2.line(img, (0, r), (W, r), (150, 185, 150) if heavy else (205, 218, 205), K(2) if heavy else 1)
        if heavy:
            cv2.putText(img, "%d' N" % n, (K(4), r - K(4)), cv2.FONT_HERSHEY_SIMPLEX, 0.45 * k, (40, 100, 40), K(1), cv2.LINE_AA)
    for n in range(int(np.floor((y0 - EW0) / FT)), int(np.ceil((y1 - EW0) / FT)) + 1):
        c = cv((x0, EW0 + n * FT))[0]; heavy = n % 5 == 0
        cv2.line(img, (c, 0), (c, H), (150, 185, 150) if heavy else (205, 218, 205), K(2) if heavy else 1)
        if heavy:
            cv2.putText(img, "%d' W" % n, (c + K(4), H - K(8)), cv2.FONT_HERSHEY_SIMPLEX, 0.45 * k, (40, 100, 40), K(1), cv2.LINE_AA)


def ft_in(inches):
    f = int(inches // 12)
    return "%d' %g\"" % (f, inches - 12 * f)


def garage_sizes(img, S, Wd, L, T, k):
    """Dimension lines for the garage drawing, outside its south and east walls (outside size, and the
    inside size), so the scale can be checked after import."""
    K = lambda v: max(1, int(round(v * k)))
    col = (120, 60, 20)
    iw, il = Wd - T['west'] - T['east'], L - T['south'] - T['north']
    def label(txt, at, vertical):
        (tw, th), base = cv2.getTextSize(txt, cv2.FONT_HERSHEY_SIMPLEX, 0.6 * k, K(1))
        box = np.full((th + base + K(10), tw + K(10), 3), 255, np.uint8)
        cv2.putText(box, txt, (K(5), th + K(5)), cv2.FONT_HERSHEY_SIMPLEX, 0.6 * k, col, K(1), cv2.LINE_AA)
        if vertical:
            box = cv2.rotate(box, cv2.ROTATE_90_COUNTERCLOCKWISE)
        h, w = box.shape[:2]; r0, c0 = int(at[1] - h / 2), int(at[0] - w / 2)
        if r0 >= 0 and c0 >= 0 and r0 + h <= img.shape[0] and c0 + w <= img.shape[1]:
            img[r0:r0 + h, c0:c0 + w] = box
    off = 20                                                 # inches outside the wall
    for (a, b), txt, vertical in ((((0, -off), (Wd, -off)), 'E-W  outside %s,  inside %s' % (ft_in(Wd), ft_in(iw)), False),
                                  (((Wd + off, 0), (Wd + off, L)), 'N-S  outside %s,  inside %s' % (ft_in(L), ft_in(il)), True)):
        p, q = S([a, b])
        cv2.arrowedLine(img, tuple(map(int, (p + q) / 2)), tuple(map(int, p)), col, K(2), tipLength=0.03)
        cv2.arrowedLine(img, tuple(map(int, (p + q) / 2)), tuple(map(int, q)), col, K(2), tipLength=0.03)
        for e, w in ((a, (a[0], 0) if not vertical else (Wd, a[1])), (b, (b[0], 0) if not vertical else (Wd, b[1]))):
            u, v = S([e, w]); cv2.line(img, tuple(map(int, u)), tuple(map(int, v)), col, K(1))
        label(txt, (p + q) / 2, vertical)


def save_png(path, img, dpi):
    """PNG with its dpi stored (a pHYs chunk), so a drawing program places it at its true size."""
    import struct, zlib
    b = cv2.imencode('.png', img)[1].tobytes()
    ppm = int(round(dpi / 0.0254))
    data = struct.pack('>IIB', ppm, ppm, 1)
    chunk = struct.pack('>I', len(data)) + b'pHYs' + data + struct.pack('>I', zlib.crc32(b'pHYs' + data) & 0xffffffff)
    i = 8 + 4 + 4 + 13 + 4                               # after the signature and the IHDR chunk
    open(path, 'wb').write(b[:i] + chunk + b[i:])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--yard', required=True); ap.add_argument('--crosses', required=True)
    ap.add_argument('--survey', required=True, help='comma-separated survey_log files')
    ap.add_argument('--survey-yard', help='survey_log files from the same SLAM session as --yard and '
                    '--crosses (for the yard tags positions in the map); default --survey')
    ap.add_argument('--ceiling', default=str(HERE.parent / 'slam' / 'ceiling_tags.json'))
    ap.add_argument('--out', default=str(HERE.parent / 'slam' / 'site_map'))
    ap.add_argument('--scale-in-per-ft', type=float, default=None,
                    help='drawing to scale for a drawing program (e.g. 0.25 for 1/4 in = 1 ft): 100 px per foot, '
                         'feet grid from tag 2, garage sizes written on, no side table, dpi stored in the PNG')
    a = ap.parse_args()
    SCALED = a.scale_in_per_ft is not None

    # ── marks found by the robot ──
    tags = wall_tags(a.survey.split(','))
    ytags = wall_tags((a.survey_yard or a.survey).split(','))
    cr = {}
    for l in open(a.crosses):
        d = json.loads(l)
        if d.get('cross_map'):
            cr.setdefault(d['label'], []).append(d['cross_map'])
    names = {'c_a': 'cross 1', 'c_b': 'cross 2', 'c_c': 'cross 3', 'p2_c': 'cross 1', 'p2_a': 'cross 2', 'p2_b': 'cross 3'}
    found_map = {names.get(k, k): np.median(v, 0) for k, v in cr.items()}
    for t in (3, 4, 15, 18):
        if t in ytags and 'map' in ytags[t]:
            found_map['tag %d' % t] = np.array(ytags[t]['map'])
    use = [k for k in OUTDOOR if k in found_map]
    f, th, s = sim_fit([found_map[k] for k in use], [TAPE[k] for k in use])
    resid = {k: np.array(TAPE[k]) - f(found_map[k]) for k in use}
    loo = {}
    for k in use:
        rest = [j for j in use if j != k]
        g, _, _ = sim_fit([found_map[j] for j in rest], [TAPE[j] for j in rest])
        loo[k] = float(np.hypot(*(np.array(TAPE[k]) - g(found_map[k]))))
    SIG = 1.5

    def warp(P):
        P = np.asarray(P, float); Y = f(P)
        if not use:
            return Y
        C = np.array([f(found_map[k]) for k in use]); D = np.array([resid[k] for k in use])
        w = np.exp(-((Y[..., None, :] - C) ** 2).sum(-1) / (2 * SIG ** 2))         # ... x marks
        wsum = w.sum(-1, keepdims=True)
        corr = (w @ D) / np.maximum(wsum, 1e-9) * np.minimum(wsum, 1.0)            # fades out away from the marks
        return Y + corr

    # ── canvas: shop frame, south up (row = x), west right (col = y) ──
    PX = 100 / 0.3048 if SCALED else 50                # pixels per metre (scaled: 100 px per foot)
    zk = PX / 50                                         # line widths and lettering grow with it
    K = lambda v: max(1, int(round(v * zk)))
    x0, x1, y0, y1 = (-5.4, 8.0, -4.8, 12.6) if SCALED else (-4.6, 8.0, -3.6, 12.6)
    H, W = int((x1 - x0) * PX), int((y1 - y0) * PX)
    img = np.full((H, W, 3), 128, np.uint8)
    cv = lambda q: (int(round((q[1] - y0) * PX)), int(round((q[0] - x0) * PX)))
    garage = json.load(open(HERE.parent / 'scratch' / 'garage' / 'garage_overlay.json'))
    ga, gb = garage['sw_corner_shop']; gth = math.radians(garage['turn_deg'])
    G = GO.G
    Wd, L, T = G['W'], G['L'], G['T']
    S = lambda pts: np.array([cv(q) for q in GO.to_shop(pts, ga, gb, gth)], np.int32)
    inside = np.zeros((H, W), np.uint8)
    cv2.fillPoly(inside, [S([(0, 0), (Wd, 0), (Wd, L), (0, L)])], 1)

    # yard: SLAM occupancy, every canvas pixel outside the garage looked up through the inverse warp
    ym = json.load(open(a.yard))
    occ = np.array(ym['data'], np.int16).reshape(ym['h'], ym['w'])
    rr, cc = np.nonzero(inside == 0)
    shop_pts = np.c_[x0 + rr / PX, y0 + cc / PX]
    # invert the warp by fixed-point iteration from the similarity's inverse
    fi, _, _ = sim_fit([TAPE[k] for k in use], [found_map[k] for k in use])
    M = fi(shop_pts)
    for _ in range(4):
        M = M + fi(shop_pts) - fi(warp(M))
    gi = ((M[:, 0] - ym['origin'][0]) / ym['res']).astype(int); gj = ((M[:, 1] - ym['origin'][1]) / ym['res']).astype(int)
    okp = (gi >= 0) & (gi < ym['w']) & (gj >= 0) & (gj < ym['h'])
    val = np.full(len(rr), -1, np.int16); val[okp] = occ[gj[okp], gi[okp]]
    col = np.full((len(rr), 3), 128, np.uint8)
    col[val == 0] = (236, 240, 236); col[val > 50] = (40, 40, 40)
    img[rr, cc] = col

    # shop: the lidar count grid
    z = np.load(GO.SNAP); hit, pas = z['hit'].astype(np.float32), z['passed'].astype(np.float32)
    g = np.full(hit.shape, 128, np.float32); g[pas > 0] = 240
    dark = np.clip(hit / 12, 0, 1) * (hit > pas * 0.3); g = g * (1 - dark) + 30 * dark
    Mg = np.array([[0, 1 / (PX * GO.GR), (x0 - GO.GX0) / GO.GR], [1 / (PX * GO.GR), 0, (y0 - GO.GY0) / GO.GR]], np.float32)
    base = cv2.warpAffine(g, Mg, (W, H), flags=cv2.INTER_AREA | cv2.WARP_INVERSE_MAP, borderValue=128)
    shop_rgb = cv2.cvtColor(np.clip(base, 0, 255).astype(np.uint8), cv2.COLOR_GRAY2BGR)
    img[inside > 0] = shop_rgb[inside > 0]

    # garage drawing over the shop: walls, openings, the confirmed pieces
    ov = img.copy()
    wall = np.zeros((H, W), np.uint8)
    cv2.fillPoly(wall, [S([(0, 0), (Wd, 0), (Wd, L), (0, L)])], 255)
    cv2.fillPoly(wall, [S([(T['west'], T['south']), (Wd - T['east'], T['south']), (Wd - T['east'], L - T['north']), (T['west'], L - T['north'])])], 0)
    for side, ops in G['openings'].items():
        for s0, s1, sill, head in ops:
            if side in ('south', 'north'):
                yy = (-2, T['south'] + 2) if side == 'south' else (L - T['north'] - 2, L + 2)
                poly = [(s0, yy[0]), (s1, yy[0]), (s1, yy[1]), (s0, yy[1])]
            else:
                xx = (-2, T['west'] + 2) if side == 'west' else (Wd - T['east'] - 2, Wd + 2)
                poly = [(xx[0], s0), (xx[1], s0), (xx[1], s1), (xx[0], s1)]
            cv2.fillPoly(wall, [S(poly)], 0) if sill <= 0 else None
    ov[wall > 0] = (70, 110, 200)
    img = cv2.addWeighted(ov, 0.6, img, 0.4, 0)
    for k, (gx0, gx1, gy0, gy1) in G['items'].items():
        conf = k in G['confirmed_by_eric_2026_12_03']
        if not conf:
            continue
        cv2.polylines(img, [S([(gx0, gy0), (gx1, gy0), (gx1, gy1), (gx0, gy1)])], True, (0, 140, 255), K(2))

    # grid, zero lines
    if SCALED:
        feet_grid(img, cv, x0, x1, y0, y1, zk)
        garage_sizes(img, S, Wd, L, T, zk)
    for gx in ([] if SCALED else range(int(np.ceil(x0)), int(x1) + 1)):
        cv2.line(img, cv((gx, y0)), cv((gx, y1)), (175, 200, 175), 1)
        cv2.putText(img, 'x %d' % gx, (3, cv((gx, 0))[1] - 3), cv2.FONT_HERSHEY_SIMPLEX, 0.38, (60, 110, 60), 1)
    for gy in ([] if SCALED else range(int(np.ceil(y0)), int(y1) + 1)):
        cv2.line(img, cv((x0, gy)), cv((x1, gy)), (175, 200, 175), 1)
        cv2.putText(img, 'y %d' % gy, (cv((0, gy))[0] + 3, 12), cv2.FONT_HERSHEY_SIMPLEX, 0.38, (60, 110, 60), 1)
    cv2.line(img, cv((NS0, y0)), cv((NS0, y1)), (0, 165, 255), K(1), cv2.LINE_AA)
    cv2.line(img, cv((x0, EW0)), cv((x1, EW0)), (0, 165, 255), K(1), cv2.LINE_AA)

    rows = []
    def mark(name, tape, found, kind, how, extra=None):
        colr = {'tag': (40, 40, 220), 'cross': (40, 160, 40), 'ceiling': (200, 60, 200)}[kind]
        if tape is not None:
            cv2.circle(img, cv(tape), K(10), colr, K(2), cv2.LINE_AA)
        if found is not None:
            cv2.circle(img, cv(found), K(5), colr, -1, cv2.LINE_AA)
            if tape is not None:
                cv2.line(img, cv(tape), cv(found), colr, K(1), cv2.LINE_AA)
        p = found if found is not None else tape
        lab = name.replace('ceiling ', 'C')            # short on the map, full name in the table
        org = (cv(p)[0] + K(8), cv(p)[1] - K(7))
        cv2.putText(img, lab, org, cv2.FONT_HERSHEY_SIMPLEX, 0.45 * zk, (255, 255, 255), K(3), cv2.LINE_AA)
        cv2.putText(img, lab, org, cv2.FONT_HERSHEY_SIMPLEX, 0.45 * zk, colr, K(1), cv2.LINE_AA)
        r = {'mark': name, 'kind': kind, 'tape': None if tape is None else [round(v, 3) for v in tape],
             'found': None if found is None else [round(float(v), 3) for v in found], 'how': how}
        if tape is not None and found is not None:
            r['off_m'] = round(float(math.dist(tape, found)), 3)
        if extra:
            r.update(extra)
        rows.append(r)

    for k in ('cross 1', 'cross 2', 'cross 3', 'tag 3', 'tag 4'):
        fm = found_map.get(k)
        mark(k, TAPE[k], None if fm is None else f(fm), 'cross' if 'cross' in k else 'tag', 'yard SLAM, similarity fit',
             {'leave_one_out_m': round(loo[k], 3)} if k in loo else None)
    for t in (15, 18):
        if 'tag %d' % t in found_map:
            mark('tag %d' % t, None, warp(found_map['tag %d' % t]), 'tag', 'yard SLAM through the fit (not taped)')
    for t in (2, 5, 6, 7):
        rec = tags.get(t, {})
        fp = rec.get('shop_inside')
        mark('tag %d' % t, TAPE.get('tag %d' % t), fp, 'tag', 'forward camera from inside, lidar localiser pose',
             {'n': rec.get('n_inside'), 'range_m': rec.get('range_m'), 'height_m': rec.get('height_m')} if fp else None)
    ceil = json.load(open(a.ceiling)) if Path(a.ceiling).exists() else {'tags': {}}
    for k, v in sorted(ceil['tags'].items(), key=lambda kv: int(kv[0])):
        mark('ceiling %s' % k, None, (v['x'], v['y']), 'ceiling', 'ceiling camera, %d sightings' % v['n'], {'scatter_m': v.get('scatter_m')})

    # compass rose (south up, west right)
    cx, cy = W - K(90), K(80)
    for (dx, dy, lab) in ((0, -45, 'S'), (0, 45, 'N'), (-45, 0, 'E'), (45, 0, 'W')):
        dx, dy = dx * zk, dy * zk
        cv2.arrowedLine(img, (cx, cy), (int(cx + dx), int(cy + dy)), (30, 30, 30), K(2), tipLength=0.25)
        cv2.putText(img, lab, (cx + int(dx * 1.35) - K(6), cy + int(dy * 1.35) + K(6)), cv2.FONT_HERSHEY_SIMPLEX, 0.7 * zk, (0, 0, 0), K(2))
    if SCALED:
        dpi = 100 / a.scale_in_per_ft
        txt = ['Site map %s, to scale: %g in = 1 ft (100 px = 1 ft, stored as %g dpi)' % (
                   __import__('time').strftime('%Y-%m-%d'), a.scale_in_per_ft, dpi),
               'South up, west right. Grid 1 ft, heavy every 5 ft, in feet west and north of tag 2.',
               "Rings: Eric's tape. Dots: found by the robot. C8..C14: ceiling tags. Blue: garage walls."]
        bh = 100 * int(np.ceil((K(14) + len(txt) * K(19)) / 100))     # a whole number of feet, so the grid stays on 1 ft
        band = np.full((bh, W, 3), 255, np.uint8)
        for i, t in enumerate(txt):
            cv2.putText(band, t, (K(10), K(22) + i * K(19)), cv2.FONT_HERSHEY_SIMPLEX, 0.5 * zk, (0, 0, 0), K(1), cv2.LINE_AA)
        img = np.vstack([band, img]); H = img.shape[0]
        save_png(a.out + '.png', img, dpi)
        json.dump({'scale': '%g in = 1 ft' % a.scale_in_per_ft, 'px_per_ft': 100, 'dpi': dpi,
                   'size_px': [W, H], 'size_ft': [round(W / 100, 2), round(H / 100, 2)],
                   'size_in_at_scale': [round(W / dpi, 3), round(H / dpi, 3)],
                   'top_left_shop_m': [x0, y0], 'marks': rows}, open(a.out + '.json', 'w'), indent=1)
        print('wrote', a.out + '.png', W, 'x', H, 'px =', round(W / 100, 2), 'x', round(H / 100, 2), 'ft')
        return
    # legend and table
    pad = 560
    canvas = np.full((H, W + pad, 3), 255, np.uint8); canvas[:, :W] = img
    y = 24
    def put(t, c=(0, 0, 0), sc=0.45, b=1):
        nonlocal y
        cv2.putText(canvas, t, (W + 12, y), cv2.FONT_HERSHEY_SIMPLEX, sc, c, b, cv2.LINE_AA); y += 19
    put('Site map, %s' % __import__('time').strftime('%Y-%m-%d'), sc=0.6, b=2)
    put('Shop frame (m): x north, y west. South up, 1 m grid.')
    put('Orange lines: the zero lines (threshold, chalk line).')
    put('Shop: lidar grid + garage drawing (brown walls, orange')
    put('  pieces Eric confirmed). Yard: SLAM map tied to the marks.')
    put('Rings: tape. Dots: found by the robot.')
    put('Yard fit: turn %.1f deg, SLAM scale x%.3f' % (math.degrees(th), s))
    y += 8
    put('mark          tape (x, y)      found (x, y)     off   l-o-o', sc=0.42, b=1)
    for r in rows:
        t = '(%5.2f,%6.2f)' % tuple(r['tape']) if r['tape'] else '      -       '
        fnd = '(%5.2f,%6.2f)' % tuple(r['found']) if r['found'] else '      -       '
        off = '%4.2f' % r['off_m'] if 'off_m' in r else '  - '
        lo = '%4.2f' % r['leave_one_out_m'] if 'leave_one_out_m' in r else ''
        put('%-12s %s %s %s %s' % (r['mark'], t, fnd, off, lo), sc=0.4)
    y += 8
    put('Outside: off = fit residual; l-o-o = fitted without it.', sc=0.4)
    put('Inside: forward camera + lidar localiser, no fit.', sc=0.4)
    put('Tags 15, 18: not taped. C9 etc.: ceiling tags, 2.62 m up.', sc=0.4)
    cv2.imwrite(a.out + '.png', canvas)
    json.dump({'yard_fit': {'turn_deg': math.degrees(th), 'scale': s, 'marks': use}, 'marks': rows,
               'wall_tags': {str(k): v for k, v in tags.items()}}, open(a.out + '.json', 'w'), indent=1)
    print('wrote', a.out + '.png')
    for r in rows:
        print(r)


if __name__ == '__main__':
    main()
