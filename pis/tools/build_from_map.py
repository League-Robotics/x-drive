#!/usr/bin/env python3
"""Flat-surface model of the room built from the LIDAR MAP: where things are
comes from the SLAM map (crisp outlines at the lidar's height, 31 cm); the
depth camera only says how tall each one is.

    uv run --with numpy --with scipy --with opencv-python-headless --with trimesh --with matplotlib \\
        pis/tools/build_from_map.py pis/slam/maps/NAME.png --capture pis/slam/capture/NAME

(NAME.json beside the PNG holds the map's resolution and origin.)

  1. The room's direction: the long straight runs of occupied cells.
  2. The room: the open floor the robot drove on, without the thin rays the
     lidar sent out through doorways.
  3. Free-standing furniture: patches of not-free floor that open floor goes
     all the way round. Each becomes a box (four sides and a top).
  4. Wall faces: straight runs of occupied cells along the room's two
     directions, each one a rectangle standing on the floor.
  5. Heights: for every face and box, the highest thing the depth camera saw
     there (from the capture's stills, each squared to the room first).
  6. Openings: stretches of the room's edge where the lidar saw out.
Writes OUT/surfaces.glb, surfaces.json, on_map.png (the faces drawn on the
map) and rendered views.
"""
import argparse
import json
import math
import sys
from pathlib import Path

import cv2
import numpy as np
from scipy import ndimage

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))


def runs_along(q, axis, res, band=0.045, gap=0.22, min_len=0.45, min_fill=0.6):
    """Straight runs of occupied cells along one room axis. q: Nx2 cell centres in room axes.
    Returns [(offset across, start along, end along, cell indices)], longest first, each cell used once."""
    along, across = q[:, axis], q[:, 1 - axis]
    cands = []
    for off in np.arange(across.min(), across.max() + res, res):
        idx = np.nonzero(np.abs(across - off) <= band)[0]
        if len(idx) < min_len / res * min_fill:
            continue
        idx = idx[np.argsort(along[idx])]
        a = along[idx]
        br = np.nonzero(np.diff(a) > gap)[0]
        for i0, i1 in zip(np.r_[0, br + 1], np.r_[br, len(a) - 1]):
            length = a[i1] - a[i0]
            seg = idx[i0:i1 + 1]
            cover = len(np.unique(np.round(along[seg] / res))) * res / max(length, res)
            if length >= min_len and cover >= min_fill:
                cands.append((length, float(np.median(across[seg])), float(a[i0]), float(a[i1]), seg))
    cands.sort(key=lambda c: -c[0])
    used = np.zeros(len(q), bool)
    out = []
    for length, off, s0, s1, seg in cands:
        fresh = seg[~used[seg]]
        if len(fresh) < 0.7 * len(seg):
            continue                                              # mostly the same cells as a longer run
        used[seg] = True
        out.append((off, s0, s1, seg))
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('map', type=Path)
    ap.add_argument('--capture', type=Path, help='stills for heights (capture_tour.py)')
    ap.add_argument('--out', type=Path)
    ap.add_argument('--aisle', type=float, default=0.3, help='a piece is free-standing if it stays this far from every wall, m')
    ap.add_argument('--default-height', type=float, default=1.0, help='where the depth camera saw nothing')
    a = ap.parse_args()
    meta = json.loads(a.map.with_suffix('.json').read_text())
    img = cv2.imread(str(a.map), cv2.IMREAD_GRAYSCALE)
    res, (ox, oy) = meta['res'], meta['origin']
    H, W = img.shape
    free, occ = img > 200, img < 60
    out = a.out or (a.capture / 'surfaces_map' if a.capture else a.map.parent / (a.map.stem + '_surfaces'))
    out.mkdir(parents=True, exist_ok=True)

    # 1. Direction.
    segs = cv2.HoughLinesP(occ.astype(np.uint8) * 255, 1, np.pi / 360, threshold=25, minLineLength=int(0.6 / res), maxLineGap=int(0.12 / res))
    z = sum(math.hypot(x2 - x1, y2 - y1) * np.exp(4j * math.atan2(-(y2 - y1), x2 - x1)) for x1, y1, x2, y2 in segs.reshape(-1, 4))
    theta = math.atan2(z.imag, z.real) / 4.0
    c, s = math.cos(theta), math.sin(theta)
    to_room = lambda x, y: (c * x + s * y, -s * x + c * y)
    to_map = lambda u, v: (c * u - s * v, s * u + c * v)
    cell_xy = lambda rr, cc: (ox + (cc + 0.5) * res, oy + (H - 1 - rr + 0.5) * res)

    # 2. The room: open floor, minus thin rays (anything narrower than 0.4 m disappears when shrunk).
    core = ndimage.binary_opening(free, iterations=int(0.2 / res))
    lab, n = ndimage.label(core)
    room = lab == (np.argmax(np.bincount(lab.ravel())[1:]) + 1)
    room = ndimage.binary_dilation(room, iterations=int(0.2 / res)) & free
    rr, cc = np.nonzero(room)
    ru, rv = to_room(*cell_xy(rr, cc))
    u0, u1, v0, v1 = ru.min() - 0.35, ru.max() + 0.35, rv.min() - 0.35, rv.max() + 0.35      # the room's box, with its walls
    print(f'the room runs at {math.degrees(theta):.1f} degrees to the map; {room.sum() * res * res:.1f} m2 of open floor')

    # Occupied cells, in room axes.
    orr, occ_c = np.nonzero(occ)
    qu, qv = to_room(*cell_xy(orr, occ_c))
    qall = np.c_[qu, qv]
    # The room's four walls: on each side of the middle of the open floor, the line that carries the
    # most wall. (The open floor alone will not do: the lidar sees out through a doorway and the
    # floor outside looks like more room.)
    cu, cv = float(np.median(ru)), float(np.median(rv))
    long_runs = {ax: [(off, s0, s1) for off, s0, s1, _ in runs_along(qall, ax, res, min_len=1.0)] for ax in (0, 1)}

    def edge(ax, side, centre, fallback):
        best, best_len = fallback, 0.0
        cand = [r for r in long_runs[ax] if (r[0] - centre) * side > 0.8]
        for r in cand:
            total = sum(x[2] - x[1] for x in cand if abs(x[0] - r[0]) < 0.25)
            if total > best_len:
                best, best_len = r[0], total
        return best + 0.08 * side

    v0, v1 = edge(0, -1, cv, v0), edge(0, +1, cv, v1)             # walls running along u bound v
    u0, u1 = edge(1, -1, cu, u0), edge(1, +1, cu, u1)
    print(f'room box from its walls: {u1 - u0:.2f} x {v1 - v0:.2f} m')
    inroom = (qu > u0 - 0.1) & (qu < u1 + 0.1) & (qv > v0 - 0.1) & (qv < v1 + 0.1)
    q = qall[inroom]

    # 3. Free-standing furniture.
    # Not-free patches (things, and the unseen floor inside them) that keep clear of all four walls.
    notfree = ndimage.binary_closing(~free, iterations=2)
    isl_lab, n_isl = ndimage.label(notfree, structure=np.ones((3, 3)))
    boxes = []
    for k in range(1, n_isl + 1):
        ir, ic = np.nonzero(isl_lab == k)
        if len(ir) * res * res < 0.2:
            continue
        iu, iv = to_room(*cell_xy(ir, ic))
        if iu.min() > u0 + a.aisle and iu.max() < u1 - a.aisle and iv.min() > v0 + a.aisle and iv.max() < v1 - a.aisle:
            boxes.append({'u0': float(iu.min()), 'v0': float(iv.min()), 'u1': float(iu.max()), 'v1': float(iv.max())})
    in_box = np.zeros(len(q), bool)
    for b in boxes:
        in_box |= (q[:, 0] > b['u0'] - 0.1) & (q[:, 0] < b['u1'] + 0.1) & (q[:, 1] > b['v0'] - 0.1) & (q[:, 1] < b['v1'] + 0.1)

    # 4. Wall faces from what is left.
    qq = q[~in_box]
    faces = []
    for axis in (0, 1):
        mid_across = (cv if axis == 0 else cu)
        for off, s0, s1, _ in runs_along(qq, axis, res):
            # The map draws a wall two or three cells thick: a second run within 9 cm of one already
            # taken, covering the same stretch, is the same wall. Keep the face nearer the room.
            twin = next((f for f in faces if f['axis'] == axis and abs(f['off'] - off) < 0.09
                         and min(f['s1'], s1) - max(f['s0'], s0) > 0.5 * min(f['s1'] - f['s0'], s1 - s0)), None)
            if twin:
                if abs(off - mid_across) < abs(twin['off'] - mid_across):
                    twin['off'] = off
                twin['s0'], twin['s1'] = min(twin['s0'], s0), max(twin['s1'], s1)
                continue
            faces.append({'axis': axis, 'off': off, 's0': s0, 's1': s1})
    print(f'{len(boxes)} free-standing pieces, {len(faces)} wall faces ({sum(f["s1"] - f["s0"] for f in faces):.1f} m in all)')

    # 5. Heights from the depth camera.
    P = None
    if a.capture:
        import build_model as bm
        frames = bm.load(a.capture)
        for f in frames:
            f['ok'] = (f['a'] > 250) & (f['a'] < 3500)
        fixed = bm.refine_yaw(frames, theta)
        P = np.vstack([bm.backproject(f, step=3) for f in frames])
        pu, pv = to_room(P[:, 0], P[:, 1])
        P = np.c_[pu, pv, P[:, 2]]
        cells, cnt = np.unique(np.floor(P / 0.04).astype(np.int32), axis=0, return_counts=True)
        P = (cells[cnt >= 2] + 0.5) * 0.04
        print(f'{len(frames)} stills ({fixed} squared to the room), {len(P):,} depth cells for heights')

    def height(m):
        if P is None or m.sum() < 40:
            return None
        return float(np.percentile(P[m, 2], 96))

    for b in boxes:
        m = None if P is None else (P[:, 0] > b['u0'] - 0.06) & (P[:, 0] < b['u1'] + 0.06) & (P[:, 1] > b['v0'] - 0.06) & (P[:, 1] < b['v1'] + 0.06) & (P[:, 2] > 0.2)
        h = None if m is None else height(m)
        b['top'], b['height_measured'] = (h, True) if h else (a.default_height, False)
    for f in faces:
        if P is None:
            f['top'], f['height_measured'] = a.default_height, False
            continue
        al, ac = (P[:, 0], P[:, 1]) if f['axis'] == 0 else (P[:, 1], P[:, 0])
        h = height((np.abs(ac - f['off']) < 0.10) & (al > f['s0']) & (al < f['s1']) & (P[:, 2] > 0.2))
        f['top'], f['height_measured'] = (h, True) if h else (a.default_height, False)

    # 6. Openings: along each edge of the room's box, where open floor (rays included) reaches past it.
    openings = []
    fr, fc = np.nonzero(free)
    fu, fv = to_room(*cell_xy(fr, fc))
    for name, sel, along in (('u0', fu < u0 - 0.15, fv), ('u1', fu > u1 + 0.15, fv), ('v0', fv < v0 - 0.15, fu), ('v1', fv > v1 + 0.15, fu)):
        near = sel & ((np.abs(fu - (u0 if name == 'u0' else u1)) < 0.6) if name[0] == 'u' else (np.abs(fv - (v0 if name == 'v0' else v1)) < 0.6))
        t = np.sort(along[near])
        if len(t) < 20:
            continue
        br = np.nonzero(np.diff(t) > 0.25)[0]
        for i0, i1 in zip(np.r_[0, br + 1], np.r_[br, len(t) - 1]):
            if t[i1] - t[i0] >= 0.5 and (i1 - i0) > 15:
                openings.append({'edge': name, 'from': float(t[i0]), 'to': float(t[i1]), 'width': float(t[i1] - t[i0])})
    for o in openings:
        print(f'  opening in the {o["edge"]} edge: {o["width"]:.2f} m wide')

    # Rectangles in map coordinates.
    rects = [{'kind': 'floor', 'origin': [*to_map(u0, v0), 0.0], 'u': [c, s, 0.0], 'v': [-s, c, 0.0], 'w': u1 - u0, 'h': v1 - v0}]
    ux, uy = [c, s, 0.0], [-s, c, 0.0]
    for f in faces:
        o = to_map(f['s0'], f['off']) if f['axis'] == 0 else to_map(f['off'], f['s0'])
        rects.append({'kind': 'wall' if f['top'] > 1.25 else 'low', 'origin': [o[0], o[1], 0.0], 'u': ux if f['axis'] == 0 else uy, 'v': [0.0, 0.0, 1.0],
                      'w': f['s1'] - f['s0'], 'h': f['top'], 'height_measured': f['height_measured']})
    for k, b in enumerate(boxes):
        w, d, h = b['u1'] - b['u0'], b['v1'] - b['v0'], b['top']
        for (u, v), dirn, length in (((b['u0'], b['v0']), ux, w), ((b['u0'], b['v1']), ux, w), ((b['u0'], b['v0']), uy, d), ((b['u1'], b['v0']), uy, d)):
            rects.append({'kind': 'bench_side', 'bench': k, 'origin': [*to_map(u, v), 0.0], 'u': dirn, 'v': [0.0, 0.0, 1.0], 'w': length, 'h': h})
        rects.append({'kind': 'bench_top', 'bench': k, 'origin': [*to_map(b['u0'], b['v0']), h], 'u': ux, 'v': uy, 'w': w, 'h': d})
        print(f'  bench {k}: {w:.2f} x {d:.2f} m, {h:.2f} m high' + ('' if b['height_measured'] else ' (height not measured)'))
    walls = [r for r in rects if r['kind'] == 'wall']; lows = [r for r in rects if r['kind'] == 'low']
    print(f'{len(walls)} wall faces over 1.25 m ({sum(r["w"] for r in walls):.1f} m), {len(lows)} lower faces ({sum(r["w"] for r in lows):.1f} m: '
          f'fronts of things standing against the walls)')
    (out / 'surfaces.json').write_text(json.dumps({'room_direction_deg': math.degrees(theta), 'room_box': [u0, v0, u1, v1],
                                                   'benches': boxes, 'openings': openings, 'surfaces': rects}, indent=1))

    # The faces drawn on the map, to check them against it.
    S = 5
    vis = cv2.cvtColor(cv2.resize(img, (W * S, H * S), interpolation=cv2.INTER_NEAREST), cv2.COLOR_GRAY2BGR)
    px = lambda x, y: (int((x - ox) / res * S), int((H - (y - oy) / res) * S))
    col = {'wall': (214, 120, 42), 'low': (52, 104, 235), 'bench_side': (122, 175, 27)}
    for r in rects:
        if r['kind'] in col:
            p0 = np.array(r['origin'][:2]); p1 = p0 + np.array(r['u'][:2]) * r['w']
            cv2.line(vis, px(*p0), px(*p1), col[r['kind']], 3)
    x0, y0 = px(*to_map(u0, v1)); x1, y1 = px(*to_map(u1, v0))
    vis = vis[max(0, min(y0, y1) - 40):max(y0, y1) + 40, max(0, min(x0, x1) - 40):max(x0, x1) + 40]
    cv2.imwrite(str(out / 'on_map.png'), vis)

    import trimesh
    colours = {'wall': (214, 208, 196, 255), 'low': (176, 190, 205, 255), 'floor': (128, 128, 124, 255),
               'bench_side': (196, 160, 120, 255), 'bench_top': (170, 135, 95, 255)}
    to_gltf = np.array([[1, 0, 0], [0, 0, 1], [0, -1, 0]], float)
    meshes = []
    for r in rects:
        o, u, v = np.array(r['origin']), np.array(r['u']) * r['w'], np.array(r['v']) * r['h']
        m = trimesh.Trimesh(vertices=np.array([o, o + u, o + u + v, o + v]) @ to_gltf.T, faces=[[0, 1, 2], [0, 2, 3], [2, 1, 0], [3, 2, 0]], process=False)
        m.visual.face_colors = np.tile(np.array(colours[r['kind']], np.uint8), (4, 1))
        meshes.append(m)
    trimesh.util.concatenate(meshes).export(str(out / 'surfaces.glb'))

    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from mpl_toolkits.mplot3d.art3d import Poly3DCollection
    mid = np.array([*to_map((u0 + u1) / 2, (v0 + v1) / 2), 0.0])
    Rz = np.array([[c, s, 0], [-s, c, 0], [0, 0, 1]])
    for name, elev, azim in (('view_a', 34, -62), ('view_b', 34, 118), ('view_top', 89.9, -90)):
        fig = plt.figure(figsize=(11, 8), facecolor='#fcfcfb'); ax = fig.add_subplot(111, projection='3d', facecolor='#fcfcfb')
        polys, cols = [], []
        for r in sorted(rects, key=lambda r: r['kind'] != 'floor'):
            o, u, v = np.array(r['origin']), np.array(r['u']) * r['w'], np.array(r['v']) * r['h']
            polys.append((np.array([o, o + u, o + u + v, o + v]) - mid) @ Rz.T)
            cols.append((*(np.array(colours[r['kind']][:3]) / 255), 0.5 if r['kind'] == 'floor' else 0.92))
        ax.add_collection3d(Poly3DCollection(polys, facecolors=cols, edgecolors=(0.25, 0.25, 0.25, 0.9), linewidths=0.5))
        ext = max(u1 - u0, v1 - v0) / 2 + 0.2
        ax.set_xlim(-ext, ext); ax.set_ylim(-ext, ext); ax.set_zlim(0, 2 * ext * 0.45)
        ax.set_box_aspect((1, 1, 0.45)); ax.view_init(elev=elev, azim=azim); ax.set_axis_off()
        fig.suptitle(f'Shop from the lidar map: {len(walls)} wall faces, {len(lows)} lower fronts, {len(boxes)} free-standing benches',
                     x=0.02, ha='left', fontsize=13, fontweight='bold')
        fig.tight_layout(); fig.savefig(out / f'{name}.png', dpi=120); plt.close(fig)
    print(f'wrote {out}/surfaces.glb, surfaces.json, on_map.png, view_a.png, view_b.png, view_top.png')


if __name__ == '__main__':
    main()
