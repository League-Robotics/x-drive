"""White lines on the floor in heimdall's downward camera: thin bright stripes, as segments.

No ROS and no camera here: tag_camera.py hands in each frame and puts the result in tags.json.

find_lines(gray, exclude) -> list of {'p1': [u, v], 'p2': [u, v], 'angle_deg', 'length_px', 'width_px'}
in the frame's own pixels. angle_deg is the line's direction against straight up the picture (the
robot's forward): 0 runs fore and aft, +-90 runs across; positive leans to the right going up.

How: work at 960 wide; a white top-hat (the frame minus its opening with a disc wider than any
chalk line) keeps thin bright things and drops broad bright floor; threshold it well above the
floor's own speckle; drop small blobs; Hough segments; join segments that lie on one line.
The robot's own parts (wheels, the depth camera and its cable, at the bottom) and the white paper
round any tags are masked out first.
"""
import math

import cv2
import numpy as np

WORK_W = 960


def robot_mask(h, w):
    """True where the picture shows floor, not the robot (fractions of the picture: the bottom
    band with the depth camera and cable, and the two front wheels in the lower corners)."""
    m = np.ones((h, w), bool)
    m[int(0.80 * h):, :] = False
    m[int(0.64 * h):, :int(0.14 * w)] = False
    m[int(0.64 * h):, int(0.82 * w):] = False
    return m


def find_lines(gray, exclude_quads=(), min_len_frac=0.12):
    H, W = gray.shape[:2]
    s = WORK_W / W
    g = cv2.resize(gray, (WORK_W, int(round(H * s))), interpolation=cv2.INTER_AREA) if s != 1 else gray
    h, w = g.shape
    ok = robot_mask(h, w)
    for q in exclude_quads:                      # tags: their white paper is a bright square
        q = np.asarray(q, np.float32) * s
        c = q.mean(0)
        big = (c + (q - c) * 1.9).astype(np.int32)
        m = np.zeros((h, w), np.uint8)
        cv2.fillPoly(m, [big], 1)
        ok &= m == 0
    g = cv2.GaussianBlur(g, (5, 5), 0)          # chalk is patchy: smooth it into a stripe
    th = cv2.morphologyEx(g, cv2.MORPH_TOPHAT, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (31, 31)))
    vals = th[ok]
    if vals.size == 0:
        return []
    # The floor's speckle, from the median and the median absolute deviation (a line in view does
    # not move these, where it would move a mean and a standard deviation). Chalk measured 45 to 75
    # here, bare floor under 30 at the 99th percentile (2026-12-02).
    med = float(np.median(vals))
    mad = float(np.median(np.abs(vals - med))) * 1.4826
    lim = max(30.0, med + 6.0 * mad)
    floor_lo = float(np.median(g[ok])) - 45.0    # darker than this is not bare floor
    bw = ((th > lim) & ok).astype(np.uint8)
    bw = cv2.morphologyEx(bw, cv2.MORPH_CLOSE, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5)))
    n, lab, stats, _ = cv2.connectedComponentsWithStats(bw, 8)
    keep = np.zeros(n, bool)
    for i in range(1, n):
        x, y, ww, hh, area = stats[i]
        if max(ww, hh) >= min_len_frac * w * 0.6 and area >= 60:
            keep[i] = True                      # long enough to be part of a line
    bw = keep[lab].astype(np.uint8)
    segs = cv2.HoughLinesP(bw * 255, 1, math.pi / 180, threshold=40, minLineLength=int(min_len_frac * w), maxLineGap=20)
    if segs is None:
        return []
    segs = [r.astype(float) for r in np.asarray(segs).reshape(-1, 4)]
    if len(segs) > 150:                          # a busy pattern (a calibration board, a grating): not floor lines
        segs = sorted(segs, key=lambda r: -math.hypot(r[2] - r[0], r[3] - r[1]))[:150]
    # Join segments on one line: same direction within 6 degrees, within 12 px of each other's line.
    groups = []
    for x1, y1, x2, y2 in segs:
        a = math.atan2(y2 - y1, x2 - x1) % math.pi
        for gr in groups:
            da = abs((a - gr['a'] + math.pi / 2) % math.pi - math.pi / 2)
            nx, ny = -math.sin(gr['a']), math.cos(gr['a'])
            dist = max(abs((x1 - gr['x']) * nx + (y1 - gr['y']) * ny), abs((x2 - gr['x']) * nx + (y2 - gr['y']) * ny))
            if da < math.radians(6) and dist < 12:
                gr['pts'] += [(x1, y1), (x2, y2)]
                break
        else:
            groups.append({'a': a, 'x': x1, 'y': y1, 'pts': [(x1, y1), (x2, y2)]})
    # Refine only the strongest candidates (most segment length behind them).
    for gr in groups:
        P = np.array(gr['pts']).reshape(-1, 2, 2)
        gr['len'] = float(np.hypot(*(P[:, 1] - P[:, 0]).T).sum())
    groups = sorted(groups, key=lambda gr: -gr['len'])[:20]
    out = []
    ys, xs = np.nonzero(bw)
    near_bw = cv2.dilate(bw, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (9, 9))) > 0
    for gr in groups:
        P = np.array(gr['pts'])
        c = P.mean(0)
        _, _, vt = np.linalg.svd(P - c, full_matrices=False)
        d = vt[0]
        # Refine with every stripe pixel near the line, and measure its width.
        nrm = np.array([-d[1], d[0]])
        lo, hi = P.min(0) - 15, P.max(0) + 15
        box = (xs >= lo[0]) & (xs <= hi[0]) & (ys >= lo[1]) & (ys <= hi[1])
        off = np.full(len(xs), 1e9)
        off[box] = (np.c_[xs[box], ys[box]] - c) @ nrm
        near = np.abs(off) < 15
        if near.sum() > 20:
            Q = np.c_[xs[near], ys[near]].astype(float)
            c = Q.mean(0)
            _, _, vt = np.linalg.svd(Q - c, full_matrices=False)
            d = vt[0]
            nrm = np.array([-d[1], d[0]])
            t = (Q - c) @ d
            width = float(np.percentile(np.abs((Q - c) @ nrm), 90) * 2)
        else:
            t = (P - c) @ d
            width = float('nan')
        p1, p2 = c + d * t.min(), c + d * t.max()
        if p1[1] < p2[1]:                        # p1 nearer the robot (lower in the picture)
            p1, p2 = p2, p1
        L = float(np.hypot(*(p2 - p1)))
        if L < min_len_frac * w or not (width <= 40):     # too short, or a broad bright thing (an edge of furniture)
            continue
        # A line is stripe along most of its length, not two bright spots that happen to line up.
        k = np.linspace(0, 1, max(2, int(L / 3)))[:, None]
        pts = np.rint(p1 + (p2 - p1) * k).astype(int)
        inside = (pts[:, 0] >= 0) & (pts[:, 0] < w) & (pts[:, 1] >= 0) & (pts[:, 1] < h)
        cover = float(near_bw[pts[inside, 1], pts[inside, 0]].mean()) if inside.any() else 0.0
        if cover < 0.7:
            continue
        # Chalk lies on grey floor: both sides of the stripe look like floor. The white strips
        # between a board's black squares have black on one side.
        nrm_ = np.array([-(p2 - p1)[1], (p2 - p1)[0]]) / L
        dark = []
        for side in (1, -1):
            q = np.rint(p1 + (p2 - p1) * k + nrm_ * side * (width / 2 + 8)).astype(int)
            qi = (q[:, 0] >= 0) & (q[:, 0] < w) & (q[:, 1] >= 0) & (q[:, 1] < h)
            dark.append(float((g[q[qi, 1], q[qi, 0]] < floor_lo).mean()) if qi.any() else 0.0)
        if max(dark) > 0.25:
            continue
        ang = math.degrees(math.atan2(p2[0] - p1[0], p1[1] - p2[1]))   # against straight up
        out.append({'p1': [round(float(v) / s, 1) for v in p1], 'p2': [round(float(v) / s, 1) for v in p2],
                    'angle_deg': round(ang, 1), 'length_px': round(L / s, 1), 'width_px': round(width / s, 1),
                    'cover': round(cover, 2), '_c': (p1 + p2) / 2, '_d': (p2 - p1) / L})
    # One stripe can still come out as several lines: keep the longest of any that run within
    # 6 degrees of each other and pass within 20 px of each other's middle.
    out.sort(key=lambda l: -l['length_px'])
    kept = []
    for l in out:
        dup = False
        for k_ in kept:
            ang = math.degrees(math.acos(min(1.0, abs(float(l['_d'] @ k_['_d'])))))
            perp = abs(float((l['_c'] - k_['_c']) @ np.array([-k_['_d'][1], k_['_d'][0]])))
            if ang < 6 and perp < 20:
                dup = True
                break
        if not dup:
            kept.append(l)
    for l in kept:
        del l['_c'], l['_d']
    return kept


def find_dots(gray, exclude_quads=(), min_px=20, max_px=90):
    """White dots on the floor: compact bright blobs, as {'centre': [u, v], 'diam_px', 'fill', 'contrast'}
    in the frame's own pixels. min_px/max_px: diameter at the 960-wide working size. Paint drips and
    specks pass too; the caller matches dots to where they are expected."""
    H, W = gray.shape[:2]
    s = WORK_W / W
    g = cv2.resize(gray, (WORK_W, int(round(H * s))), interpolation=cv2.INTER_AREA) if s != 1 else gray
    h, w = g.shape
    ok = robot_mask(h, w)
    for q in exclude_quads:
        q = np.asarray(q, np.float32) * s
        c = q.mean(0)
        m = np.zeros((h, w), np.uint8)
        cv2.fillPoly(m, [(c + (q - c) * 1.9).astype(np.int32)], 1)
        ok &= m == 0
    g = cv2.GaussianBlur(g, (3, 3), 0)
    # Brighter than the floor round it: the frame less a wide box blur (constant cost, where an
    # opening this wide made the reader drop to half a frame a second on the Pi).
    th = np.clip(g.astype(np.int16) - cv2.blur(g, (2 * max_px + 1, 2 * max_px + 1)).astype(np.int16), 0, 255).astype(np.uint8)
    vals = th[ok]
    if vals.size == 0:
        return []
    med = float(np.median(vals)); mad = float(np.median(np.abs(vals - med))) * 1.4826
    bw = ((th > max(30.0, med + 6.0 * mad)) & ok).astype(np.uint8)
    n, lab, stats, cent = cv2.connectedComponentsWithStats(bw, 8)
    out = []
    for i in range(1, n):
        x, y, ww, hh, area = stats[i]
        d = max(ww, hh)
        if d < min_px or d > max_px or min(ww, hh) < 0.55 * d:
            continue
        fill = area / (math.pi * (d / 2) ** 2)
        if fill < 0.5:
            continue
        out.append({'centre': [round(float(cent[i][0]) / s, 1), round(float(cent[i][1]) / s, 1)],
                    'diam_px': round(d / s, 1), 'fill': round(float(fill), 2), 'contrast': round(float(th[lab == i].mean()), 1)})
    return sorted(out, key=lambda d: -d['diam_px'])


def find_crosses(gray, floor, exclude_quads=(), max_pts=8000):
    """Eric's yard marks since 2026-12-03: white spray-painted crosses, two bars several cm wide and
    tens of cm long at right angles, with drips round them. They are lines, not dots: too wide for
    find_lines (sized for the 15-20 px chalk), so the paint is found against the floor's own level
    and the bars are found on the floor itself. floor: pixel -> [ahead, left] m (tag_camera.Floor).

    Paint = brighter than a very wide blur of the frame (the paint clipped out of it first) by 40 grey
    levels (spray reads 60 to 100 above, bare concrete and paint specks less or too small). Each paint
    pixel goes onto the floor; for each direction the paint's profile across it is taken: a bar is a
    tall peak about 5 cm wide. The best direction and the one at right angles give the two bars, their
    crossing the centre. Both must be bars: paint within 3 cm of each line spread over 10 cm or more
    along it (specks and smudges fail), and together the two bars must hold 70 % of the paint
    (stains fail). Returns [] or one cross:
    {'centre_m', 'angle_deg' (first bar's direction, 0 = ahead), 'arms_m', 'peaks', 'in_bars', 'in_view',
     'bars': two lines as [[ahead, left], [ahead, left]] end points}."""
    H, W = gray.shape[:2]
    s = WORK_W / W
    g = cv2.resize(gray, (WORK_W, int(round(H * s))), interpolation=cv2.INTER_AREA) if s != 1 else gray
    g = cv2.GaussianBlur(g, (5, 5), 0)
    ok = robot_mask(*g.shape)
    for q in exclude_quads:
        q = np.asarray(q, np.float32) * s
        c = q.mean(0)
        m = np.zeros(g.shape, np.uint8)
        cv2.fillPoly(m, [(c + (q - c) * 1.9).astype(np.int32)], 1)
        ok &= m == 0
    gf = g.astype(np.float32)
    med = float(np.median(gf[ok]))
    clip = np.minimum(gf, med + 8.0)
    clip[~ok] = med
    small = cv2.resize(clip, (clip.shape[1] // 4, clip.shape[0] // 4), interpolation=cv2.INTER_AREA)
    level = cv2.resize(cv2.blur(small, (61, 61)), (clip.shape[1], clip.shape[0]), interpolation=cv2.INTER_LINEAR)
    m = ((gf - level > 40.0) & ok).astype(np.uint8)
    m = cv2.morphologyEx(m, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8)) > 0
    vv, uu = np.nonzero(m)
    if len(uu) < 400:
        return []
    if len(uu) > max_pts:
        k = np.random.default_rng(0).choice(len(uu), max_pts, replace=False)
        uu, vv = uu[k], vv[k]
    P = np.asarray(floor(np.c_[uu / s, vv / s]))
    def prof(a):
        a = a % 180                    # the offset must be for the normal at the angle filed
        n = np.array([math.cos(math.radians(a)), math.sin(math.radians(a))])
        u = P @ n
        h, e = np.histogram(u, bins=np.arange(u.min() - 0.02, u.max() + 0.03, 0.01))
        hs = np.convolve(h, np.ones(5), 'same')
        k = int(np.argmax(hs))
        return (float(hs[k]), a, float(e[k] + 0.005))
    best = [prof(a) for a in range(0, 180, 6)]                 # coarse, then 1 degree round the best two
    best.sort(reverse=True)
    for a0 in (best[0][1], (best[0][1] + 90) % 180):
        best += [prof(a) for a in range(a0 - 5, a0 + 6)]
    best.sort(reverse=True)
    s1, a1, c1 = best[0]
    a2 = (a1 + 90) % 180
    s2, _, c2 = max(b for b in best if abs(((b[1] - a2 + 90) % 180) - 90) <= 4)
    n1 = np.array([math.cos(math.radians(a1)), math.sin(math.radians(a1))])
    n2 = np.array([math.cos(math.radians(a2)), math.sin(math.radians(a2))])
    c = np.linalg.solve(np.vstack([n1, n2]), np.array([c1, c2]))
    arms, bars = [], []
    in_bars = np.zeros(len(P), bool)
    for n, cc in ((n1, c1), (n2, c2)):
        t = np.array([-n[1], n[0]])
        near = np.abs(P @ n - cc) < 0.03
        in_bars |= near
        if near.sum() <= 50:
            return []
        along = P[near] @ t - c @ t
        lo, hi = float(np.percentile(along, 5)), float(np.percentile(along, 95))
        arms.append(round(hi - lo, 3))
        bars.append([[round(float(v), 4) for v in c + lo * t], [round(float(v), 4) for v in c + hi * t]])
    if min(arms) < 0.10:
        return []
    # a painted cross keeps most of its paint in its two bars (0.80 to 0.98 on the yard crosses);
    # a stain or rough patch read as paint spreads it about (0.57 on the shop floor, 2026-12-03)
    if in_bars.mean() < 0.70:
        return []
    return [{'centre_m': [round(float(c[0]), 4), round(float(c[1]), 4)], 'angle_deg': (a1 + 90) % 180,
             'arms_m': arms, 'peaks': [round(s1 / 5, 1), round(s2 / 5, 1)], 'bars': bars,
             'in_bars': round(float(in_bars.mean()), 3),
             'in_view': bool(0.15 < c[0] < 0.40 and abs(c[1]) < 0.24)}]
