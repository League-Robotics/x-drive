#!/usr/bin/env python3
"""Build a textured 3D model of the room from a capture tour (capture_tour.py):
flat surfaces found in the depth data, each with a texture assembled from the
photographs, written as one glTF file (.glb) that Blender and browsers open.

    uv run --with numpy --with opencv-python-headless --with trimesh --with pillow --with ultralytics \\
        pis/tools/build_model.py pis/slam/capture/NAME

What it does:
  1. Masks: pixels whose depth changed between the two shots of a still
     (something moved), and people found by a detector (YOLO segmentation),
     are left out of everything.
  2. Surfaces: the floor (z = 0) and vertical planes (walls, bench and shelf
     fronts), found as lines in the top view of the masked depth points and
     cut to where points actually are.
  3. Textures: for every surface, each photo that saw it is warped square-on
     ("deskewed") and the pieces are combined, weighted to the closest and
     most head-on view; a photo only counts where its depth agrees that it
     is looking at that surface and not at something in front of it.
  4. Output: NAME/model/shop.glb, the textures as PNGs, and plan.png (the
     surfaces in top view).

Not here yet: anything that is not flat (clutter, cables), bench tops (the
camera is 10 cm off the floor and never sees them), ceilings.
"""
import argparse
import io
import json
import math
import sys
import zipfile
from pathlib import Path

import cv2
import numpy as np


def load(capture):
    idx = json.loads((capture / 'index.json').read_text())
    frames = []
    for e in idx:
        f = {}
        for tag in 'ab':
            p = capture / f'{e["n"]:04d}_{tag}.zip'
            if not p.exists():
                break
            z = zipfile.ZipFile(p)
            f[tag] = cv2.imdecode(np.frombuffer(z.read('depth.png'), np.uint8), cv2.IMREAD_UNCHANGED)
            if tag == 'a':
                f['color'] = cv2.imdecode(np.frombuffer(z.read('color.png'), np.uint8), cv2.IMREAD_COLOR)
                f['meta'] = json.loads(z.read('meta.json'))
        if 'color' in f and 'b' in f:
            f['T'] = np.array(f['meta']['T_map_camera'])
            f['n'] = e['n']
            frames.append(f)
    return frames


def people_masks(frames):
    """Per frame, True where a person is (dilated). Images are stored upside down: turn them for the detector."""
    try:
        from ultralytics import YOLO
        model = YOLO('yolov8n-seg.pt')
    except Exception as exc:
        print('  (no person detector: %s)' % exc)
        return [np.zeros(f['color'].shape[:2], bool) for f in frames], 0
    out, found = [], 0
    for f in frames:
        img = cv2.rotate(f['color'], cv2.ROTATE_180) if f['meta'].get('upside_down') else f['color']
        m = np.zeros(img.shape[:2], bool)
        r = model.predict(img, classes=[0], conf=0.25, verbose=False)[0]
        if r.masks is not None:
            for k in r.masks.data.cpu().numpy():
                m |= cv2.resize(k, (img.shape[1], img.shape[0])) > 0.5
        if m.any():
            found += 1
            m = cv2.dilate(m.astype(np.uint8), np.ones((25, 25), np.uint8)) > 0
        out.append(cv2.rotate(m.astype(np.uint8), cv2.ROTATE_180) > 0 if f['meta'].get('upside_down') else m)
    return out, found


def backproject(f, step=2):
    fx, fy, cx, cy = f['meta']['K']
    d = f['a'][::step, ::step].astype(np.float32) / 1000.0
    ok = f['ok'][::step, ::step]
    v, u = np.mgrid[0:f['a'].shape[0]:step, 0:f['a'].shape[1]:step].astype(np.float32)
    z = d[ok]
    p = np.stack([(u[ok] - cx) * z / fx, (v[ok] - cy) * z / fy, z, np.ones_like(z)], 1) @ f['T'].T
    return p[:, :3]


def refine_yaw(frames, theta, max_deg=8.0):
    """Turn each still about its own camera so that the flat face it sees most of runs along one of
    the room's two directions. The robot's heading at each still is off by a few degrees (measured
    2026-11-30: scatter of 4 degrees against the lidar map's walls), which shows as the same wall
    found several times at slightly different angles. Returns how many stills were corrected."""
    rng = np.random.default_rng(0)
    fixed = 0
    for f in frames:
        p = backproject(f, step=3)
        p = p[(p[:, 2] > 0.2) & (p[:, 2] < 1.3)]
        if len(p) < 3000:
            continue
        xy = p[:, :2]
        best = (0, None)
        for _ in range(150):
            i, j = rng.integers(0, len(xy), 2)
            d = xy[j] - xy[i]
            n = np.linalg.norm(d)
            if n < 0.5:
                continue
            d /= n
            c = int((np.abs((xy[:, 0] - xy[i, 0]) * -d[1] + (xy[:, 1] - xy[i, 1]) * d[0]) < 0.025).sum())
            if c > best[0]:
                best = (c, (xy[i], d))
        if best[0] < 0.3 * len(xy):
            continue                                              # no single clear face: leave it
        p0, d = best[1]
        q = xy[np.abs((xy[:, 0] - p0[0]) * -d[1] + (xy[:, 1] - p0[1]) * d[0]) < 0.025]
        d = np.linalg.eigh(np.cov((q - q.mean(0)).T))[1][:, 1]
        off = ((math.atan2(d[1], d[0]) - theta + math.pi / 4) % (math.pi / 2)) - math.pi / 4
        if abs(math.degrees(off)) > max_deg or abs(math.degrees(off)) < 0.3:
            continue
        c, s = math.cos(-off), math.sin(-off)
        cam = f['T'][:3, 3].copy()
        R = np.eye(4); R[:2, :2] = [[c, -s], [s, c]]
        A = np.eye(4); A[:3, 3] = -cam
        B = np.eye(4); B[:3, 3] = cam
        f['T'] = B @ R @ A @ f['T']
        if 'Tinv' in f:
            f['Tinv'] = np.linalg.inv(f['T'])
        fixed += 1
    return fixed


def find_walls(pts, tol=0.03, min_cells=350, max_planes=24, seed=1):
    """Vertical planes as lines in the top view. Returns [(point on line, unit direction, inlier points)]."""
    rng = np.random.default_rng(seed)
    cells = np.unique(np.floor(pts / 0.04).astype(np.int32), axis=0)            # one vote per 4 cm cell
    P = (cells + 0.5) * 0.04
    P = P[(P[:, 2] > 0.15) & (P[:, 2] < 1.9)]
    out = []
    for _ in range(max_planes):
        if len(P) < min_cells:
            break
        best = None
        xy = P[:, :2]
        for _ in range(500):
            i, j = rng.integers(0, len(xy), 2)
            d = xy[j] - xy[i]
            n = np.linalg.norm(d)
            if n < 0.3:
                continue
            d /= n
            dist = np.abs((xy[:, 0] - xy[i, 0]) * -d[1] + (xy[:, 1] - xy[i, 1]) * d[0])
            c = int((dist < tol).sum())
            if best is None or c > best[0]:
                best = (c, xy[i].copy(), d.copy())
        if best is None or best[0] < min_cells:
            break
        _, p0, d = best
        dist = np.abs((xy[:, 0] - p0[0]) * -d[1] + (xy[:, 1] - p0[1]) * d[0])
        inl = dist < tol
        q = xy[inl]
        c = q.mean(0)
        w, vecs = np.linalg.eigh(np.cov((q - c).T))
        d = vecs[:, 1]
        dist = np.abs((xy[:, 0] - c[0]) * -d[1] + (xy[:, 1] - c[1]) * d[0])
        inl = dist < tol
        out.append((c, d, P[inl]))
        P = P[~(dist < tol * 2)]
    return out


def segments(c, d, inl, cams, min_len=0.5, gap=0.3, min_fill=0.25):
    """Cut a wall line into rectangles where there are points. Yields dicts: origin, u axis, v axis, width, height, normal."""
    s = (inl[:, :2] - c) @ d
    z = inl[:, 2]
    order = np.argsort(s)
    s, z = s[order], z[order]
    breaks = np.nonzero(np.diff(s) > gap)[0]
    starts = np.r_[0, breaks + 1]
    ends = np.r_[breaks, len(s) - 1]
    n2 = np.array([-d[1], d[0]])
    for a, b in zip(starts, ends):
        w = s[b] - s[a]
        if w < min_len:
            continue
        zz = z[a:b + 1]
        z0, z1 = max(0.0, float(np.percentile(zz, 2))), float(np.percentile(zz, 98))
        if z1 - z0 < 0.25:
            continue
        fill = len(zz) * 0.04 * 0.04 / (w * (z1 - z0))            # how much of the rectangle has points
        if fill < min_fill:
            continue
        mid = c + d * (s[a] + s[b]) / 2
        side = np.sign(np.median((cams[:, :2] - mid) @ n2)) or 1.0
        yield {'origin': np.array([*(c + d * s[a]), z0]), 'u': np.array([d[0], d[1], 0.0]), 'v': np.array([0.0, 0.0, 1.0]),
               'w': float(w), 'h': float(z1 - z0), 'normal': np.array([n2[0] * side, n2[1] * side, 0.0]), 'kind': 'wall'}


def texture(rect, frames, res, depth_tol=0.07):
    """Deskew every photo that saw this rectangle onto it and combine. Returns RGBA uint8 (row 0 = top), coverage 0..1."""
    W, H = max(8, int(rect['w'] / res)), max(8, int(rect['h'] / res))
    us = (np.arange(W) + 0.5) * rect['w'] / W
    vs = (np.arange(H) + 0.5) * rect['h'] / H
    uu, vv = np.meshgrid(us, vs[::-1])                              # row 0 at the top (v = h)
    P = rect['origin'] + uu[..., None] * rect['u'] + vv[..., None] * rect['v']
    P4 = np.concatenate([P, np.ones((H, W, 1))], -1).reshape(-1, 4)
    acc = np.zeros((H * W, 3), np.float64)
    wsum = np.zeros(H * W, np.float64)
    centre = rect['origin'] + rect['u'] * rect['w'] / 2 + rect['v'] * rect['h'] / 2
    for f in frames:
        Tinv = f['Tinv']
        cam_pos = f['T'][:3, 3]
        to_cam = cam_pos - centre
        if np.linalg.norm(to_cam) > 4.5 + max(rect['w'], rect['h']) / 2 or to_cam @ rect['normal'] <= 0.02:
            continue                                                 # too far, or behind the surface
        pc = P4 @ Tinv.T
        z = pc[:, 2]
        fx, fy, cx, cy = f['meta']['K']
        front = z > 0.25
        u = np.where(front, fx * pc[:, 0] / np.where(front, z, 1) + cx, -1)
        v = np.where(front, fy * pc[:, 1] / np.where(front, z, 1) + cy, -1)
        h, w = f['a'].shape
        inside = front & (u >= 1) & (u < w - 2) & (v >= 1) & (v < h - 2)
        if inside.sum() < 50:
            continue
        ui, vi = np.clip(np.round(u).astype(int), 0, w - 1), np.clip(np.round(v).astype(int), 0, h - 1)
        d = f['a'][vi, ui].astype(np.float32) / 1000.0
        good = inside & f['ok'][vi, ui] & (np.abs(d - z) < depth_tol)        # this photo really sees this surface here
        if good.sum() < 50:
            continue
        ray = cam_pos - P4[:, :3]
        dist = np.linalg.norm(ray, axis=1)
        cosi = np.clip((ray @ rect['normal']) / np.maximum(dist, 1e-6), 0.0, 1.0)
        wgt = np.where(good, (cosi ** 2) / np.maximum(dist, 0.3) ** 2, 0.0) ** 3    # sharpened: mostly the best view
        col = cv2.remap(f['color'], u.reshape(H, W).astype(np.float32), v.reshape(H, W).astype(np.float32),
                        cv2.INTER_LINEAR).reshape(-1, 3)
        acc += col * wgt[:, None]
        wsum += wgt
    seen = wsum > 0
    rgb = np.zeros((H * W, 3), np.uint8)
    rgb[seen] = np.clip(acc[seen] / wsum[seen, None], 0, 255)
    rgba = np.dstack([rgb.reshape(H, W, 3)[:, :, ::-1], (seen.reshape(H, W) * 255).astype(np.uint8)])
    return rgba, float(seen.mean())


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('capture', type=Path)
    ap.add_argument('--res', type=float, default=0.006, help='texture resolution, metres per pixel')
    ap.add_argument('--no-people', action='store_true', help='skip the person detector')
    ap.add_argument('--max-range', type=float, default=3.5)
    a = ap.parse_args()
    out = a.capture / 'model'
    out.mkdir(exist_ok=True)

    frames = load(a.capture)
    print(f'{len(frames)} stills')
    if not frames:
        sys.exit('nothing to build from')
    pm, n_people = ([np.zeros(f['color'].shape[:2], bool) for f in frames], 0) if a.no_people else people_masks(frames)
    moved = 0
    for f, person in zip(frames, pm):
        da, db = f['a'].astype(np.int32), f['b'].astype(np.int32)
        valid = (da > 200) & (da < a.max_range * 1000)
        # Moved between the two shots: more than depth noise (which grows with range), and a patch
        # of it, not the speckle along depth edges.
        motion = valid & (db > 0) & (np.abs(da - db) > 60 + 0.05 * da)
        motion = cv2.morphologyEx(motion.astype(np.uint8), cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
        motion = cv2.dilate(motion, np.ones((21, 21), np.uint8)) > 0
        moved += motion.mean() > 0.01
        f['ok'] = valid & ~motion & ~person
        f['Tinv'] = np.linalg.inv(f['T'])
    print(f'masks: a person in {n_people} stills, something moving in {moved}')

    pts = np.vstack([backproject(f) for f in frames])
    cams = np.array([f['T'][:3, 3] for f in frames])
    print(f'{len(pts):,} depth points')

    rects = []
    for c, d, inl in find_walls(pts):
        rects += list(segments(c, d, inl, cams))
    fl = pts[np.abs(pts[:, 2]) < 0.06]
    if len(fl) > 2000:
        x0, y0 = np.percentile(fl[:, 0], 1), np.percentile(fl[:, 1], 1)
        x1, y1 = np.percentile(fl[:, 0], 99), np.percentile(fl[:, 1], 99)
        rects.append({'origin': np.array([x0, y0, 0.0]), 'u': np.array([1.0, 0, 0]), 'v': np.array([0, 1.0, 0]),
                      'w': float(x1 - x0), 'h': float(y1 - y0), 'normal': np.array([0, 0, 1.0]), 'kind': 'floor'})
    print(f'{sum(r["kind"] == "wall" for r in rects)} vertical surfaces, {sum(r["kind"] == "floor" for r in rects)} floor')

    import trimesh
    from PIL import Image
    scene = trimesh.Scene()
    to_gltf = np.array([[1, 0, 0], [0, 0, 1], [0, -1, 0]], float)            # map (z up) -> glTF (y up)
    kept = []
    for k, r in enumerate(rects):
        res = a.res * (2.5 if r['kind'] == 'floor' else 1.0)
        rgba, cover = texture(r, frames, res)
        if cover < 0.08:
            continue
        name = f'{r["kind"]}_{k:02d}'
        cv2.imwrite(str(out / f'{name}.png'), cv2.cvtColor(rgba, cv2.COLOR_RGBA2BGRA))
        o, u, v = r['origin'], r['u'] * r['w'], r['v'] * r['h']
        verts = np.array([o, o + u, o + u + v, o + v]) @ to_gltf.T
        mesh = trimesh.Trimesh(vertices=verts, faces=[[0, 1, 2], [0, 2, 3]], process=False)
        mat = trimesh.visual.material.PBRMaterial(baseColorTexture=Image.fromarray(rgba, 'RGBA'), alphaMode='MASK',
                                                  alphaCutoff=0.5, doubleSided=True, metallicFactor=0.0, roughnessFactor=1.0)
        mesh.visual = trimesh.visual.TextureVisuals(uv=np.array([[0, 0], [1, 0], [1, 1], [0, 1]], float), material=mat)
        scene.add_geometry(mesh, node_name=name)
        kept.append((name, r, cover, rgba.shape))
        print(f'  {name}: {r["w"]:.2f} x {r["h"]:.2f} m, texture {rgba.shape[1]} x {rgba.shape[0]}, {cover * 100:.0f} % covered')
    scene.export(str(out / 'shop.glb'))

    # Top view of the surfaces, for checking.
    allp = np.vstack([np.vstack([r['origin'][:2], (r['origin'] + r['u'] * r['w'] + r['v'] * (r['h'] if r['kind'] == 'floor' else 0))[:2]]) for _, r, _, _ in kept])
    lo, hi = allp.min(0) - 0.3, allp.max(0) + 0.3
    s = 110.0
    img = np.full((int((hi[1] - lo[1]) * s), int((hi[0] - lo[0]) * s), 3), 252, np.uint8)
    px = lambda p: (int((p[0] - lo[0]) * s), int((hi[1] - p[1]) * s))
    sub = pts[::40]
    for p in sub[(sub[:, 2] > 0.15) & (sub[:, 2] < 1.9)]:
        cv2.circle(img, px(p), 1, (205, 205, 205), -1)
    for name, r, cover, _ in kept:
        if r['kind'] == 'wall':
            a0, a1 = r['origin'], r['origin'] + r['u'] * r['w']
            cv2.line(img, px(a0), px(a1), (214, 120, 42), 3)
            m = (a0 + a1) / 2
            cv2.line(img, px(m), px(m + r['normal'] * 0.15), (52, 104, 235), 2)
    for c in cams:
        cv2.circle(img, px(c), 4, (122, 175, 27), -1)
    cv2.imwrite(str(out / 'plan.png'), img)
    (out / 'surfaces.json').write_text(json.dumps([{'name': n, 'kind': r['kind'], 'origin': r['origin'].tolist(), 'u': r['u'].tolist(),
                                                    'v': r['v'].tolist(), 'w': r['w'], 'h': r['h'], 'covered': c} for n, r, c, _ in kept], indent=1))
    print(f'wrote {out / "shop.glb"} ({len(kept)} surfaces), plan.png, and one PNG per surface')


if __name__ == '__main__':
    main()
