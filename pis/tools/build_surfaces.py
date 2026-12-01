#!/usr/bin/env python3
"""Flat-surface model of the room, no textures: the floor, vertical faces
(walls, bench and shelf fronts) and horizontal faces (shelves, undersides),
as plain rectangles in one glTF file, from the 3D points already collected.

    uv run --with numpy --with scipy --with opencv-python-headless --with trimesh --with matplotlib \\
        pis/tools/build_surfaces.py [--capture pis/slam/capture/NAME] [--points pis/slam/model/data/shop.bin]

How surfaces are found:
  - The room's two wall directions are taken from the points themselves (most
    vertical structure lies along one of two directions at right angles).
  - Vertical faces: lines in the top view. A line is kept if it runs along one
    of the room's directions (it is then snapped exactly to it) or has strong
    support on its own. Lines that are the same surface seen twice (parallel,
    within 10 cm, overlapping) are merged. Each is cut to where points are.
  - Horizontal faces: heights where many points lie, and at each, patches of
    at least 0.25 m2, boxed along the room's directions.
Writes OUT/surfaces.glb, surfaces.json, plan.png and two rendered views.
"""
import argparse
import json
import math
import sys
from pathlib import Path

import numpy as np
from scipy import ndimage

HERE = Path(__file__).resolve().parent
CELL = 0.04


def load_points(a):
    pts = []
    if a.points and Path(a.points).exists():
        p = np.fromfile(a.points, np.float32).reshape(-1, 6)[:, :3]
        pts.append(p); print(f'{len(p):,} points from the 3D map ({a.points})')
    if a.capture:
        sys.path.insert(0, str(HERE))
        import build_model as bm
        import cv2
        frames = bm.load(Path(a.capture))
        for f in frames:
            da, db = f['a'].astype(np.int32), f['b'].astype(np.int32)
            valid = (da > 200) & (da < 3500)
            motion = valid & (db > 0) & (np.abs(da - db) > 60 + 0.05 * da)
            motion = cv2.dilate(cv2.morphologyEx(motion.astype(np.uint8), cv2.MORPH_OPEN, np.ones((5, 5), np.uint8)),
                                np.ones((21, 21), np.uint8)) > 0
            f['ok'] = valid & ~motion
        if a.map:
            th_map, _ = map_room(a.map, Path(a.map).with_suffix('.json'))
            print(f'  headings corrected on {bm.refine_yaw(frames, th_map)} of {len(frames)} stills (each still\'s main face squared to the room)')
        p = np.vstack([bm.backproject(f, step=3) for f in frames])
        pts.append(p); print(f'{len(p):,} depth points from {len(frames)} stills ({a.capture})')
    if not pts:
        sys.exit('no points')
    P = np.vstack(pts)
    cells, counts = np.unique(np.floor(P / CELL).astype(np.int32), axis=0, return_counts=True)
    keep = counts >= 2                                         # a cell needs two points: drops stray noise
    return (cells[keep] + 0.5) * CELL


def ransac_lines(P, tol=0.03, min_cells=300, max_lines=40, seed=3):
    rng = np.random.default_rng(seed)
    P = P[(P[:, 2] > 0.15) & (P[:, 2] < 1.9)]
    out = []
    for _ in range(max_lines):
        if len(P) < min_cells:
            break
        xy = P[:, :2]
        best = (0, None, None)
        for _ in range(700):
            i, j = rng.integers(0, len(xy), 2)
            d = xy[j] - xy[i]
            n = np.linalg.norm(d)
            if n < 0.4:
                continue
            d /= n
            c = int((np.abs((xy[:, 0] - xy[i, 0]) * -d[1] + (xy[:, 1] - xy[i, 1]) * d[0]) < tol).sum())
            if c > best[0]:
                best = (c, xy[i].copy(), d.copy())
        if best[0] < min_cells:
            break
        _, p0, d = best
        inl = np.abs((xy[:, 0] - p0[0]) * -d[1] + (xy[:, 1] - p0[1]) * d[0]) < tol
        q = xy[inl]; c = q.mean(0)
        d = np.linalg.eigh(np.cov((q - c).T))[1][:, 1]
        dist = np.abs((xy[:, 0] - c[0]) * -d[1] + (xy[:, 1] - c[1]) * d[0])
        out.append({'c': c, 'd': d, 'pts': P[dist < tol]})
        P = P[dist >= tol * 2]
    return out


def room_direction(lines):
    """The wall direction, modulo 90 degrees, weighted by how many points each line holds."""
    ang = np.array([math.atan2(l['d'][1], l['d'][0]) for l in lines])
    wgt = np.array([len(l['pts']) for l in lines], float)
    z = (wgt * np.exp(4j * ang)).sum()
    return math.atan2(z.imag, z.real) / 4.0


def snap_and_merge(lines, theta, snap_deg=8.0, strong=900, merge_m=0.10):
    axes = [np.array([math.cos(theta), math.sin(theta)]), np.array([-math.sin(theta), math.cos(theta)])]
    groups = {0: [], 1: []}
    loose = []
    for l in lines:
        ang = math.atan2(l['d'][1], l['d'][0])
        off = [abs(((ang - (theta + k * math.pi / 2) + math.pi / 2) % math.pi) - math.pi / 2) for k in (0, 1)]
        k = int(np.argmin(off))
        if math.degrees(off[k]) <= snap_deg:
            d = axes[k]; n = np.array([-d[1], d[0]])
            groups[k].append({'d': d, 'n': n, 'off': float(np.median(l['pts'][:, :2] @ n)), 'pts': l['pts']})
        elif len(l['pts']) >= strong:
            d = l['d'] / np.linalg.norm(l['d']); n = np.array([-d[1], d[0]])
            loose.append({'d': d, 'n': n, 'off': float(np.median(l['pts'][:, :2] @ n)), 'pts': l['pts']})
    merged = []
    for k, g in groups.items():
        g.sort(key=lambda l: l['off'])
        used = [False] * len(g)
        for i, a in enumerate(g):
            if used[i]:
                continue
            pts = [a['pts']]; used[i] = True; offs = [a['off']]; wts = [len(a['pts'])]
            s0, s1 = np.percentile(a['pts'][:, :2] @ a['d'], [1, 99])
            for j in range(i + 1, len(g)):
                b = g[j]
                if used[j] or b['off'] - np.average(offs, weights=wts) > merge_m:
                    continue
                t0, t1 = np.percentile(b['pts'][:, :2] @ b['d'], [1, 99])
                if min(s1, t1) - max(s0, t0) > -0.3:              # overlapping or nearly touching along the wall
                    pts.append(b['pts']); used[j] = True; offs.append(b['off']); wts.append(len(b['pts']))
                    s0, s1 = min(s0, t0), max(s1, t1)
            merged.append({'d': a['d'], 'n': a['n'], 'off': float(np.average(offs, weights=wts)), 'pts': np.vstack(pts), 'axis': k})
    for l in loose:
        l['axis'] = -1
    return merged + loose


def wall_rects(l, view, min_len=0.4, gap=0.3, min_fill=0.3):
    s = l['pts'][:, :2] @ l['d']; z = l['pts'][:, 2]
    o = np.argsort(s); s, z = s[o], z[o]
    br = np.nonzero(np.diff(s) > gap)[0]
    for a, b in zip(np.r_[0, br + 1], np.r_[br, len(s) - 1]):
        w = s[b] - s[a]
        if w < min_len:
            continue
        zz = z[a:b + 1]
        z0, z1 = max(0.0, float(np.percentile(zz, 2))), float(np.percentile(zz, 98))
        if z0 < 0.25:
            z0 = 0.0                                          # it stands on the floor
        if z1 - z0 < 0.25 or len(zz) * CELL * CELL / (w * (z1 - z0)) < min_fill:
            continue
        base = l['n'] * l['off'] + l['d'] * s[a]
        mid = l['n'] * l['off'] + l['d'] * (s[a] + s[b]) / 2
        side = np.sign(np.median((view - mid) @ l['n'])) or 1.0
        yield {'kind': 'vertical', 'origin': [float(base[0]), float(base[1]), z0], 'u': [float(l['d'][0]), float(l['d'][1]), 0.0],
               'v': [0.0, 0.0, 1.0], 'w': float(w), 'h': float(z1 - z0), 'normal': [float(l['n'][0] * side), float(l['n'][1] * side), 0.0],
               'snapped': l['axis'] >= 0}


def horizontal_rects(P, theta, min_area=0.25, min_fill=0.45):
    c, s = math.cos(theta), math.sin(theta)
    R = np.array([[c, s], [-s, c]])                          # map -> room axes
    hist, edges = np.histogram(P[:, 2], bins=np.arange(-0.2, 2.2, 0.02))
    smooth = ndimage.uniform_filter1d(hist.astype(float), 3)
    peaks = [i for i in range(1, len(smooth) - 1) if smooth[i] >= smooth[i - 1] and smooth[i] > smooth[i + 1]
             and smooth[i] > 1.8 * np.median(smooth[smooth > 0]) and edges[i] > 0.12]
    out = []
    for i in peaks:
        zc = (edges[i] + edges[i + 1]) / 2
        layer = P[np.abs(P[:, 2] - zc) < 0.035]
        q = layer[:, :2] @ R.T
        lo = q.min(0)
        g = np.zeros(tuple(np.ceil((q.max(0) - lo) / 0.05).astype(int) + 1), bool)
        ij = ((q - lo) / 0.05).astype(int)
        g[ij[:, 0], ij[:, 1]] = True
        g = ndimage.binary_closing(g, iterations=2)
        lab, n = ndimage.label(g)
        for k, sl in enumerate(ndimage.find_objects(lab), 1):
            comp = lab[sl] == k
            w, h = comp.shape[0] * 0.05, comp.shape[1] * 0.05
            if comp.sum() * 0.0025 < min_area or comp.mean() < min_fill or min(w, h) < 0.2:
                continue
            a0 = lo + np.array([sl[0].start, sl[1].start]) * 0.05
            o = a0 @ R                                        # room axes -> map
            out.append({'kind': 'horizontal', 'origin': [float(o[0]), float(o[1]), float(zc)],
                        'u': [c, s, 0.0], 'v': [-s, c, 0.0], 'w': float(w), 'h': float(h), 'normal': [0.0, 0.0, 1.0], 'snapped': True})
    return out


def bench_boxes(rects, P, theta, min_area=0.35):
    """Furniture as boxes. Horizontal faces stacked over the same patch of floor are the shelves
    of one bench or cabinet: its footprint is their union, its height the highest thing seen
    over that footprint. Returns (boxes, the rects that are NOT part of a box)."""
    c, s = math.cos(theta), math.sin(theta)
    R = np.array([[c, s], [-s, c]])
    hs = [r for r in rects if r['kind'] == 'horizontal']
    fp = []                                                    # footprints in room axes: x0, y0, x1, y1
    for r in hs:
        o = np.array(r['origin'][:2]) @ R.T
        fp.append([o[0], o[1], o[0] + r['w'], o[1] + r['h']])
    groups = []
    for i, f in sorted(enumerate(fp), key=lambda t: -(t[1][2] - t[1][0]) * (t[1][3] - t[1][1])):
        for g in groups:
            b = g['box']
            ix = max(0.0, min(b[2], f[2]) - max(b[0], f[0])) * max(0.0, min(b[3], f[3]) - max(b[1], f[1]))
            if ix > 0.5 * (f[2] - f[0]) * (f[3] - f[1]):       # mostly over an existing footprint: same piece
                g['members'].append(i)
                g['box'] = [min(b[0], f[0]), min(b[1], f[1]), max(b[2], f[2]), max(b[3], f[3])]
                break
        else:
            groups.append({'box': list(f), 'members': [i]})
    q = P[:, :2] @ R.T
    boxes = []
    for g in groups:
        x0, y0, x1, y1 = g['box']
        if (x1 - x0) * (y1 - y0) < min_area:
            continue
        inside = (q[:, 0] > x0) & (q[:, 0] < x1) & (q[:, 1] > y0) & (q[:, 1] < y1) & (P[:, 2] > 0.2)
        if inside.sum() < 50:
            continue
        top = float(np.percentile(P[inside, 2], 97))
        shelves = sorted(round(hs[i]['origin'][2], 2) for i in g['members'])
        boxes.append({'x0': x0, 'y0': y0, 'x1': x1, 'y1': y1, 'top': top, 'shelves': shelves})
    used = {id(hs[i]) for g in groups for i in g['members'] if (g['box'][2] - g['box'][0]) * (g['box'][3] - g['box'][1]) >= min_area}
    rest = []
    for r in rects:
        if id(r) in used:
            continue
        if r['kind'] == 'vertical':                            # a face that is a side of a box is replaced by the box's side
            e0 = np.array(r['origin'][:2]) @ R.T
            e1 = (np.array(r['origin'][:2]) + np.array(r['u'][:2]) * r['w']) @ R.T
            if any(b['x0'] - 0.15 < min(e0[0], e1[0]) and max(e0[0], e1[0]) < b['x1'] + 0.15 and
                   b['y0'] - 0.15 < min(e0[1], e1[1]) and max(e0[1], e1[1]) < b['y1'] + 0.15 for b in boxes):
                continue
        rest.append(r)
    faces = []
    for k, b in enumerate(boxes):
        corner = lambda x, y: (np.array([x, y]) @ R).tolist()
        w, d, h = b['x1'] - b['x0'], b['y1'] - b['y0'], b['top']
        ux, uy = [c, s, 0.0], [-s, c, 0.0]
        for (x, y), u, n, length in (((b['x0'], b['y0']), ux, [s, -c, 0.0], w), ((b['x0'], b['y1']), ux, [-s, c, 0.0], w),
                                     ((b['x0'], b['y0']), uy, [-c, -s, 0.0], d), ((b['x1'], b['y0']), uy, [c, s, 0.0], d)):
            faces.append({'kind': 'bench_side', 'bench': k, 'origin': [*corner(x, y), 0.0], 'u': u, 'v': [0.0, 0.0, 1.0],
                          'w': float(length), 'h': h, 'normal': n, 'snapped': True})
        faces.append({'kind': 'bench_top', 'bench': k, 'origin': [*corner(b['x0'], b['y0']), h], 'u': ux, 'v': uy,
                      'w': float(w), 'h': float(d), 'normal': [0.0, 0.0, 1.0], 'snapped': True})
    return boxes, rest + faces


def map_room(map_png, meta_json):
    """From the SLAM map (the lidar's slice at 31 cm, where outlines are crisp): the direction the
    room runs in, and the furniture standing free in it (islands of not-free floor that open floor
    surrounds), as boxes along that direction. Returns (theta, [x0, y0, x1, y1] in room axes)."""
    import cv2
    meta = json.loads(Path(meta_json).read_text())
    img = cv2.imread(str(map_png), cv2.IMREAD_GRAYSCALE)
    res, (ox, oy) = meta['res'], meta['origin']
    h, w = img.shape
    occ = (img < 60).astype(np.uint8) * 255
    # Direction: the long straight runs of wall, modulo 90 degrees, weighted by length.
    segs = cv2.HoughLinesP(occ, 1, np.pi / 360, threshold=25, minLineLength=int(0.6 / res), maxLineGap=int(0.12 / res))
    z = 0j
    for x1, y1, x2, y2 in (segs.reshape(-1, 4) if segs is not None else []):
        ang = math.atan2(-(y2 - y1), x2 - x1)                    # image rows go down
        z += math.hypot(x2 - x1, y2 - y1) * np.exp(4j * ang)
    theta = math.atan2(z.imag, z.real) / 4.0 if z != 0 else 0.0
    # Islands: not free, not joined to the outside.
    notfree = ndimage.binary_closing(img <= 200, iterations=2)
    lab, n = ndimage.label(notfree, structure=np.ones((3, 3)))
    border = set(np.unique(np.r_[lab[0], lab[-1], lab[:, 0], lab[:, -1]]))
    sizes = np.bincount(lab.ravel())
    outside = border | {int(np.argmax(sizes[1:]) + 1)}           # the biggest piece is the room's shell
    c, s = math.cos(theta), math.sin(theta)
    boxes = []
    for k in range(1, n + 1):
        if k in outside or sizes[k] * res * res < 0.25:
            continue
        rr, cc = np.nonzero(lab == k)
        x = ox + (cc + 0.5) * res; y = oy + (h - 1 - rr + 0.5) * res
        qx, qy = c * x + s * y, -s * x + c * y
        boxes.append([float(qx.min()), float(qy.min()), float(qx.max()), float(qy.max())])
    return theta, boxes


def on_map(rects, map_png, meta_json, tol=0.09):
    """For each vertical face: the fraction of its length that lies on something the lidar map
    has as occupied (within tol). A real wall or bench front scores high; a face conjured out of
    scattered points, or one cutting across open floor, scores low."""
    import cv2
    meta = json.loads(Path(meta_json).read_text())
    img = cv2.imread(str(map_png), cv2.IMREAD_GRAYSCALE)
    res, (ox, oy) = meta['res'], meta['origin']
    h, w = img.shape
    near = ndimage.distance_transform_edt(img >= 60) * res < tol          # within tol of an occupied cell
    free = img > 200
    for r in rects:
        if r['kind'] != 'vertical':
            continue
        n = max(3, int(r['w'] / 0.04))
        hit = open_floor = 0
        for k in range(n):
            x = r['origin'][0] + r['u'][0] * r['w'] * (k + 0.5) / n
            y = r['origin'][1] + r['u'][1] * r['w'] * (k + 0.5) / n
            rr, cc = int(h - 1 - (y - oy) / res), int((x - ox) / res)
            if 0 <= rr < h and 0 <= cc < w:
                hit += bool(near[rr, cc]); open_floor += bool(free[rr, cc] and not near[rr, cc])
        r['on_map'] = hit / n
        r['over_open_floor'] = open_floor / n


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--points', default=str(HERE.parent / 'slam' / 'model' / 'data' / 'shop.bin'))
    ap.add_argument('--capture', default='')
    ap.add_argument('--map', default='', help='SLAM map PNG (with its .json beside it): room direction and bench outlines come from it')
    ap.add_argument('--min-on-map', type=float, default=0.6, help='keep a vertical face only if this much of it lies on the lidar map')
    ap.add_argument('--out', default='')
    a = ap.parse_args()
    out = Path(a.out) if a.out else (Path(a.capture) / 'surfaces' if a.capture else HERE.parent / 'slam' / 'model' / 'surfaces')
    out.mkdir(parents=True, exist_ok=True)

    P = load_points(a)
    print(f'{len(P):,} occupied {CELL * 100:.0f} cm cells')
    lines = ransac_lines(P)
    theta = room_direction(lines)
    islands = None
    if a.map:
        theta_map, islands = map_room(a.map, Path(a.map).with_suffix('.json'))
        print(f'room direction: {math.degrees(theta_map):.1f} degrees from the SLAM map\'s walls '
              f'({math.degrees(theta):.1f} from the points, not used); {len(islands)} free-standing pieces in the map')
        theta = theta_map
    else:
        print(f'{len(lines)} candidate lines; the room runs at {math.degrees(theta):.1f} degrees to the map')
    walls = snap_and_merge(lines, theta)
    centre = np.median(P[:, :2], axis=0)
    rects = [r for l in walls for r in wall_rects(l, centre)]
    rects += horizontal_rects(P, theta)
    if islands is not None:
        # Benches from the map's outlines. Each box replaces the faces found inside it.
        c0, s0 = math.cos(theta), math.sin(theta)
        Rr = np.array([[c0, s0], [-s0, c0]])
        q = P[:, :2] @ Rr.T
        fake = []
        for x0, y0, x1, y1 in islands:
            inside = (q[:, 0] > x0) & (q[:, 0] < x1) & (q[:, 1] > y0) & (q[:, 1] < y1) & (P[:, 2] > 0.2)
            top = float(np.percentile(P[inside, 2], 97)) if inside.sum() > 50 else 0.9
            o = np.array([x0, y0]) @ Rr
            fake.append({'kind': 'horizontal', 'origin': [float(o[0]), float(o[1]), top], 'u': [c0, s0, 0.0], 'v': [-s0, c0, 0.0],
                         'w': x1 - x0, 'h': y1 - y0, 'normal': [0.0, 0.0, 1.0], 'snapped': True})
        rects = [r for r in rects if r['kind'] != 'horizontal'] + fake
    boxes, rects = bench_boxes(rects, P, theta, min_area=0.2)
    if a.map:
        on_map(rects, a.map, Path(a.map).with_suffix('.json'))
        vert = [r for r in rects if r['kind'] == 'vertical']
        bad = [r for r in vert if r['on_map'] < a.min_on_map or not r['snapped']]
        print(f'vertical faces checked against the lidar map: {len(vert) - len(bad)} lie on mapped walls or furniture; '
              f'{len(bad)} do not and are dropped ({sum(not r["snapped"] for r in bad)} off the room\'s directions, '
              f'{sum(r["over_open_floor"] > 0.3 for r in bad)} mostly over open floor)')
        for r in sorted(vert, key=lambda r: r['on_map']):
            print(f'    {r["w"]:.2f} m long, {r["origin"][2]:.2f} to {r["origin"][2] + r["h"]:.2f} m high: {r["on_map"] * 100:3.0f} % on the map, '
                  f'{r["over_open_floor"] * 100:3.0f} % over open floor{"" if r["snapped"] else ", off-axis"}{"  DROPPED" if r in bad else ""}')
        rects = [r for r in rects if r not in bad]
    for k, bx in enumerate(boxes):
        print(f'  bench {k}: {bx["x1"] - bx["x0"]:.2f} x {bx["y1"] - bx["y0"]:.2f} m, {bx["top"]:.2f} m high (highest point seen), '
              f'shelf levels at {bx["shelves"]}')
    # The floor: one rectangle along the room's directions, as big as everything found stands on.
    c_, s_ = math.cos(theta), math.sin(theta)
    Rm = np.array([[c_, s_], [-s_, c_]])
    ends = np.array([e for r in rects if r['kind'] in ('vertical', 'bench_side')
                     for e in (r['origin'][:2], (np.array(r['origin']) + np.array(r['u']) * r['w'])[:2])]) @ Rm.T
    lo, hi = ends.min(0), ends.max(0)
    o = lo @ Rm
    rects.append({'kind': 'floor', 'origin': [float(o[0]), float(o[1]), 0.0], 'u': [c_, s_, 0.0], 'v': [-s_, c_, 0.0],
                  'w': float(hi[0] - lo[0]), 'h': float(hi[1] - lo[1]), 'normal': [0.0, 0.0, 1.0], 'snapped': True})
    nv = sum(r['kind'] == 'vertical' for r in rects); nh = sum(r['kind'] == 'horizontal' for r in rects)
    nb = len(boxes)
    print(f'{nv} vertical faces ({sum(r["kind"] == "vertical" and not r["snapped"] for r in rects)} off the room\'s directions), '
          f'{nh} horizontal faces, {sum(r["kind"] == "floor" for r in rects)} floor')
    (out / 'surfaces.json').write_text(json.dumps({'room_direction_deg': math.degrees(theta), 'benches': boxes, 'surfaces': rects}, indent=1))

    import trimesh
    colours = {'vertical': (214, 208, 196, 255), 'horizontal': (150, 176, 205, 255), 'floor': (128, 128, 124, 255),
               'bench_side': (196, 160, 120, 255), 'bench_top': (170, 135, 95, 255)}
    to_gltf = np.array([[1, 0, 0], [0, 0, 1], [0, -1, 0]], float)
    meshes = []
    for r in rects:
        o, u, v = np.array(r['origin']), np.array(r['u']) * r['w'], np.array(r['v']) * r['h']
        m = trimesh.Trimesh(vertices=np.array([o, o + u, o + u + v, o + v]) @ to_gltf.T, faces=[[0, 1, 2], [0, 2, 3], [2, 1, 0], [3, 2, 0]], process=False)
        col = np.array(colours[r['kind']])
        if r['kind'] == 'vertical' and abs(r['u'][0]) < abs(r['u'][1]):
            col = col * np.array([0.86, 0.86, 0.86, 1])           # the two wall directions in two shades
        m.visual.face_colors = np.tile(col.astype(np.uint8), (4, 1))
        meshes.append(m)
    trimesh.util.concatenate(meshes).export(str(out / 'surfaces.glb'))

    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from mpl_toolkits.mplot3d.art3d import Poly3DCollection
    c, s = math.cos(-theta), math.sin(-theta)
    Rz = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])           # turn the room square to the page
    for name, elev, azim in (('view_a', 32, -62), ('view_b', 32, 118), ('view_top', 89.9, -90)):
        fig = plt.figure(figsize=(11, 8), facecolor='#fcfcfb'); ax = fig.add_subplot(111, projection='3d', facecolor='#fcfcfb')
        polys, cols = [], []
        for r in sorted(rects, key=lambda r: r['kind'] != 'floor'):
            o, u, v = np.array(r['origin']), np.array(r['u']) * r['w'], np.array(r['v']) * r['h']
            polys.append((np.array([o, o + u, o + u + v, o + v]) - [centre[0], centre[1], 0]) @ Rz.T)
            base = np.array(colours[r['kind']][:3]) / 255
            if r['kind'] == 'vertical' and abs(r['u'][0]) < abs(r['u'][1]):
                base = base * 0.86
            cols.append((*base, 0.55 if r['kind'] == 'floor' else 0.9))
        ax.add_collection3d(Poly3DCollection(polys, facecolors=cols, edgecolors=(0.25, 0.25, 0.25, 0.9), linewidths=0.5))
        allp = np.vstack(polys)
        ext = max(np.ptp(allp[:, 0]), np.ptp(allp[:, 1])) / 2 + 0.2
        ax.set_xlim(-ext, ext); ax.set_ylim(-ext, ext); ax.set_zlim(0, 2 * ext * 0.45)
        ax.set_box_aspect((1, 1, 0.45)); ax.view_init(elev=elev, azim=azim); ax.set_axis_off()
        fig.suptitle(f'Shop surfaces: {len(boxes)} benches as boxes, {sum(r["kind"] == "vertical" for r in rects)} other vertical faces, floor', x=0.02, ha='left', fontsize=13, fontweight='bold')
        fig.tight_layout(); fig.savefig(out / f'{name}.png', dpi=120); plt.close(fig)
    print(f'wrote {out}/surfaces.glb, surfaces.json, view_a.png, view_b.png, view_top.png')


if __name__ == '__main__':
    main()
