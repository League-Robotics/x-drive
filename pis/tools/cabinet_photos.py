#!/usr/bin/env python3
"""Photograph every cabinet face of the shop box model, one photo per face, and turn each photo
into that face's texture (no stitching across cabinets; Eric, 2026-12-03).

    uv run -q --with numpy --with opencv-python-headless pis/tools/cabinet_photos.py plan OUT [--allowed allowed.npz]
    uv run -q --with numpy --with opencv-python-headless pis/tools/cabinet_photos.py shoot OUT
    uv run -q --with numpy --with opencv-python-headless pis/tools/cabinet_photos.py texture OUT

plan     For each side face of each box of slam/shop_model/model.json inside the garage (walls
         left out), a standpoint square in front of it, on open floor (--clear from every box,
         inside the navigator's allowed area), with a clear line of sight, as near as lets the
         forward colour camera (Orbbec, slam/forwardcam_info.json) hold the whole face: 36 in. high
         and its full width. A face too long for the room gets the nearest standpoint that holds
         most of it ('cover' < 1). OUT/plan.json, OUT/plan.png (south up, west right).
         --yard: the outside cabinets instead: boxes whose middle is north of the shop's north wall
         (x > 2.6) or west of its west wall, seen from the patio strip YARD_FLOOR (Eric, 2026-12-04).
shoot    Drives to each standpoint (navigator goto), turns square to the face, waits until still,
         saves OUT/<face>.jpg (/api/frame/color.jpg) and a line in OUT/shots.jsonl with the pose
         before and after the grab. Stops at 10.9 V. Re-running skips faces already shot.
texture  Projects each face's four corners into its photo from the pose of the shot (lens model
         and mount from forwardcam_info.json) and warps the face out of the photo to a rectangle,
         OUT/tex/<face>.jpg, 600 px per metre; OUT/tex/faces.json lists them with their corners.
"""
import argparse, json, math, sys, time, urllib.request
from pathlib import Path

import cv2, numpy as np

HERE = Path(__file__).resolve().parent
YARD = False
SLAM = HERE.parent / 'slam'
B = 'http://golem.home'
H_BOX = 0.9144
RES, GX0, GY0, GNX, GNY = 0.02, -4.5, -4.0, 450, 400        # planning raster: shop x -4.5..4.5, y -4..4
# --yard: the patio north of the shop, between the north wall's outer face (2.667) and the cabinet row,
# from the yard door to the brown cabinet at the west end (tag 4, y 10.64). Raster x -4.5..5.5, y -4..12.
YARD_FLOOR = [(2.70, -0.5), (4.95, -0.5), (4.95, 11.3), (2.70, 11.3)]
YARD_RASTER = (0.02, -4.5, -4.0, 500, 800)


# ---------- camera ----------
def cam_model():
    c = json.load(open(SLAM / 'forwardcam_info.json'))
    x, y, z, w = c['base_to_optical_q_xyzw']
    R = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                  [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                  [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])   # optical -> base
    return np.array(c['K']), np.array(c['D']), R, np.array(c['base_to_optical_t']), c['width'], c['height']


def project(pts_shop, pose, cm, distort=True):
    """Shop points (N,3) to pixels of /api/frame/color.jpg (turned 180 deg), and depth along the axis."""
    K, D, R, t, W, Hh = cm
    x, y, th = pose
    c, s = math.cos(th), math.sin(th)
    p = np.asarray(pts_shop, float) - [x, y, 0]
    base = np.stack([c * p[:, 0] + s * p[:, 1], -s * p[:, 0] + c * p[:, 1], p[:, 2]], 1)
    opt = (base - t) @ R                                   # base -> optical
    uv, _ = cv2.projectPoints(opt.reshape(-1, 1, 3), np.zeros(3), np.zeros(3), K, D if distort else None)
    uv = uv.reshape(-1, 2)
    return np.stack([W - 1 - uv[:, 0], Hh - 1 - uv[:, 1]], 1), opt[:, 2]


# ---------- model ----------
def model():
    m = json.load(open(SLAM / 'shop_model' / 'model.json'))
    out = np.array(m['garage_outline'])
    boxes = []
    for i, b in enumerate(m['boxes']):
        c = np.array(b['corners'], float)
        if b['kind'] == 'wall':
            boxes.append({'i': i, 'kind': 'wall', 'c': c}); continue
        inside = cv2.pointPolygonTest(out.astype(np.float32), tuple(map(float, c.mean(0))), False) > 0
        boxes.append({'i': i, 'kind': b['kind'], 'c': c, 'inside': inside})
    return m, out, boxes


def raster(out, boxes):
    rc = lambda c: np.array([[(q[0] - GX0) / RES, (q[1] - GY0) / RES] for q in c]).round().astype(np.int32)
    free = np.zeros((GNY, GNX), np.uint8)
    cv2.fillPoly(free, [rc(YARD_FLOOR if YARD else out)], 1)
    owner = np.full((GNY, GNX), -1, np.int32)
    for b in boxes:
        m = np.zeros_like(free); cv2.fillPoly(m, [rc(b['c'])], 1)
        free[m > 0] = 0; owner[m > 0] = b['i']
    return free, owner


def cell(p):
    return int((p[1] - GY0) / RES), int((p[0] - GX0) / RES)


def sight(a, b, owner, me):
    """True if the floor-plan segment a->b crosses no box but `me` (b is on me's face)."""
    n = int(math.dist(a, b) / (RES / 2)) + 1
    for k in range(n - 2):              # stop short of the face itself
        q = a + (b - a) * k / n
        r, c = cell(q)
        if 0 <= r < GNY and 0 <= c < GNX and owner[r, c] >= 0 and owner[r, c] != me:
            return False
    return True


def pix_cover(face, xy, hd, cm):
    """For many robot poses (xy (N,2), headings (N,)): fraction of the face in the picture, and the
    face's area in the picture in pixels (pinhole, no distortion)."""
    K, D, R, t, W, Hh = cm
    A, Bp = face
    us = np.linspace(0, 1, 9)
    pts = np.array([[*(A + (Bp - A) * u), z] for u in us for z in (0.02, H_BOX / 2, H_BOX - 0.02)])     # (M,3)
    c, s = np.cos(hd)[:, None], np.sin(hd)[:, None]
    px, py = pts[None, :, 0] - xy[:, 0:1], pts[None, :, 1] - xy[:, 1:2]
    base = np.stack([c * px + s * py, -s * px + c * py, np.broadcast_to(pts[None, :, 2], px.shape)], 2)
    opt = (base - t) @ R
    z = opt[..., 2]
    u = K[0, 0] * opt[..., 0] / np.maximum(z, 1e-3) + K[0, 2]
    v = K[1, 1] * opt[..., 1] / np.maximum(z, 1e-3) + K[1, 2]
    inside = (z > 0.1) & (u >= 0) & (u < W) & (v >= 0) & (v < Hh)
    cov = inside.mean(1)
    # face area in pixels from its corner samples (u index 0 and 8, z low and high)
    ci = [0 * 3 + 0, 8 * 3 + 0, 8 * 3 + 2, 0 * 3 + 2]
    qu, qv = u[:, ci], v[:, ci]
    area = 0.5 * np.abs(sum(qu[:, k] * qv[:, (k + 1) % 4] - qu[:, (k + 1) % 4] * qv[:, k] for k in range(4)))
    area = np.where((z[:, ci] > 0.1).all(1), np.minimum(area, W * Hh), 0)
    return cov, area


def cover(face, pose, cm):
    """Fraction of the face (sampled) inside the picture, 0..1."""
    A, Bp = face
    s = np.linspace(0, 1, 9)
    pts = [[*(A + (Bp - A) * u), z] for u in s for z in (0.02, H_BOX / 2, H_BOX - 0.02)]
    uv, d = project(np.array(pts), pose, cm, distort=False)
    ok = (d > 0.1) & (uv[:, 0] >= 0) & (uv[:, 0] < cm[4]) & (uv[:, 1] >= 0) & (uv[:, 1] < cm[5])
    return float(ok.mean())


def plan(a):
    out_dir = Path(a.out); out_dir.mkdir(parents=True, exist_ok=True)
    m, out, boxes = model()
    free, owner = raster(out, boxes)
    dist = cv2.distanceTransform(free, cv2.DIST_L2, 5) * RES
    if a.allowed and Path(a.allowed).exists():
        z = np.load(a.allowed)['allowed']                # navigator grid: rows y from -4.4, cols x from -4.0, 1 cm
        yy, xx = np.mgrid[0:GNY, 0:GNX]
        gx, gy = GX0 + (xx + 0.5) * RES, GY0 + (yy + 0.5) * RES
        r, c = ((gy + 4.4) / 0.01).astype(int), ((gx + 4.0) / 0.01).astype(int)
        ok = (r >= 0) & (r < z.shape[0]) & (c >= 0) & (c < z.shape[1])
        al = np.zeros_like(ok); al[ok] = z[r[ok], c[ok]]
        dist[~al] = 0
    cm = cam_model()
    faces = []
    rr, cc = np.nonzero(dist >= a.clear)
    keep = (rr % 5 == 0) & (cc % 5 == 0)                  # every 10 cm
    cand = np.stack([GX0 + (cc[keep] + 0.5) * RES, GY0 + (rr[keep] + 0.5) * RES], 1)
    for b in boxes:
        if b['kind'] == 'wall' or (b['inside'] if YARD else not b['inside']):
            continue
        c = b['c']; ctr = c.mean(0)
        panels = []
        for k in range(4):
            A0, B0 = c[k], c[(k + 1) % 4]
            w0 = float(np.linalg.norm(B0 - A0))
            if w0 < 0.15:
                continue
            npan = max(1, math.ceil(w0 / a.panel))    # a long face: equal panels, one photo each (same cabinet)
            for j in range(npan):
                panels.append((k, j if npan > 1 else None, A0 + (B0 - A0) * j / npan, A0 + (B0 - A0) * (j + 1) / npan))
        for k, j, A, Bp in panels:
            w = float(np.linalg.norm(Bp - A))
            tdir = (Bp - A) / w
            n = np.array([tdir[1], -tdir[0]])
            mid = (A + Bp) / 2
            if np.dot(n, mid - ctr) < 0:
                n = -n
            # the face is hidden if the floor just in front of it is not open
            r0, c0 = cell(mid + n * 0.06)
            if not (0 <= r0 < GNY and 0 <= c0 < GNX) or free[r0, c0] == 0:
                continue
            fid = 'b%02d_%d' % (b['i'], k) + ('' if j is None else '_%d' % j)
            # every open spot, looking at the face's middle, at most --oblique deg off square
            v = mid[None, :] - cand
            dd = np.linalg.norm(v, axis=1)
            hd = np.arctan2(v[:, 1], v[:, 0])
            cosang = -(v @ n) / np.maximum(dd, 1e-6)
            ok = (cosang > math.cos(math.radians(a.oblique))) & (dd > 0.6) & (dd < 4.5)
            idx = np.nonzero(ok)[0]
            if not len(idx):
                faces.append({'id': fid, 'box': b['i'], 'kind': b['kind'], 'A': A.tolist(), 'B': Bp.tolist(), 'width': round(w, 3), 'stand': None})
                continue
            cv_, area = pix_cover((A, Bp), cand[idx], hd[idx], cm)
            order = np.lexsort((-area, -np.minimum(np.round(cv_, 2), 0.97)))
            best = None
            for j_ in order[:400]:
                q = cand[idx[j_]]
                camp = q + np.array([math.cos(hd[idx[j_]]), math.sin(hd[idx[j_]])]) * 0.2
                if all(sight(camp, A + (Bp - A) * u, owner, b['i']) for u in (0.03, 0.25, 0.5, 0.75, 0.97)):
                    best = j_; break
            if best is None:
                faces.append({'id': fid, 'box': b['i'], 'kind': b['kind'], 'A': A.tolist(), 'B': Bp.tolist(), 'width': round(w, 3), 'stand': None})
                continue
            q, h_ = cand[idx[best]], float(hd[idx[best]])
            faces.append({'id': fid, 'box': b['i'], 'kind': b['kind'], 'A': A.tolist(), 'B': Bp.tolist(), 'width': round(w, 3),
                          'stand': [round(float(q[0]), 3), round(float(q[1]), 3), round(h_, 4)],
                          'dist': round(float(dd[idx[best]]), 2), 'off_square_deg': round(math.degrees(math.acos(min(1, cosang[idx[best]]))), 1),
                          'cover': round(float(cv_[best]), 2), 'px_k': round(float(area[best]) / 1000, 1)})
    json.dump({'faces': faces, 'clear': a.clear}, open(out_dir / 'plan.json', 'w'), indent=1)
    draw_plan(out_dir / 'plan.png', out, boxes, faces)
    ok = [f for f in faces if f['stand']]
    print('%d faces, %d with a standpoint (%d whole), %d without' % (len(faces), len(ok), sum(f['cover'] >= 0.97 for f in ok),
                                                                       len(faces) - len(ok)))


def draw_plan(path, out, boxes, faces, shots=None):
    S, pad = 110, 60
    xs, ys = ((0.4, 5.2), (-1.0, 11.6)) if YARD else ((-4.3, 2.9), (-3.6, 3.2))
    W, Hh = int((ys[1] - ys[0]) * S) + 2 * pad, int((xs[1] - xs[0]) * S) + 2 * pad
    img = np.full((Hh, W, 3), 255, np.uint8)
    # south up, west right: row grows with north (x), column grows with west (y)... south at top: row = (x - xmin)
    P = lambda q: (int(pad + (q[1] - ys[0]) * S), int(pad + (q[0] - xs[0]) * S))
    cv2.polylines(img, [np.array([P(q) for q in out], np.int32)], True, (60, 60, 60), 2)
    col = {'cyan': (230, 220, 90), 'orange': (80, 170, 250), 'wall': (150, 150, 150)}
    for b in boxes:
        cv2.fillPoly(img, [np.array([P(q) for q in b['c']], np.int32)], col[b['kind']])
        cv2.polylines(img, [np.array([P(q) for q in b['c']], np.int32)], True, (40, 40, 40), 1)
    for f in faces:
        A, Bp = np.array(f['A']), np.array(f['B'])
        if not f['stand']:
            cv2.line(img, P(A), P(Bp), (0, 0, 220), 4); continue
        cv2.line(img, P(A), P(Bp), (0, 160, 0) if f['cover'] >= 0.97 else (0, 140, 230), 4)
        p = f['stand']
        cv2.circle(img, P(p), 6, (120, 40, 160), -1)
        cv2.line(img, P(p), P(((A + Bp) / 2)), (120, 40, 160), 1)
        cv2.putText(img, f['id'], (P(p)[0] + 6, P(p)[1] - 6), cv2.FONT_HERSHEY_SIMPLEX, 0.38, (60, 20, 90), 1)
    # compass rose: north is down, west is right
    cx, cy = W - 50, 50
    cv2.arrowedLine(img, (cx, cy), (cx, cy + 32), (0, 0, 0), 2, tipLength=0.3)
    cv2.putText(img, 'N', (cx - 5, cy + 48), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 0), 2)
    cv2.putText(img, 'W', (cx + 22, cy + 5), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 1)
    cv2.putText(img, 'face: green = whole face in one photo, orange = part, red = no standpoint; dot = where the robot stands',
                (12, Hh - 14), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 0, 0), 1)
    cv2.imwrite(str(path), img)


# ---------- robot ----------
def get(path, raw=False, timeout=8, tries=4):
    for k in range(tries):
        try:
            with urllib.request.urlopen(B + path, timeout=timeout) as r:
                return r.read() if raw else json.load(r)
        except (OSError, ValueError):
            if k == tries - 1:
                raise
            time.sleep(1.0)


def post(path, body):
    r = urllib.request.Request(B + path, json.dumps(body).encode(), {'Content-Type': 'application/json'})
    with urllib.request.urlopen(r, timeout=8) as f:
        return json.load(f)


def wait_nav(t=150):
    """Until the navigator has finished. Right after a goto or turn it can still say 'idle' for a
    moment: 'idle' only counts once it has been seen doing something else (or after 4 s)."""
    t0, moved = time.time(), False
    while time.time() - t0 < t:
        time.sleep(0.8)
        n = get('/api/nav')
        if n['state'] not in ('idle', 'arrived', 'failed'):
            moved = True
        elif n['state'] in ('arrived', 'failed') or moved or time.time() - t0 > 4:
            return n
    post('/api/nav/stop', {})
    return get('/api/nav')


def good(s):
    """A shot taken where it was planned (the navigator can stop short), with the face in the picture."""
    return math.dist(s['pose'][:2], s['stand'][:2]) < 0.35 and s['cover'] >= 0.6


def shoot(a):
    out_dir = Path(a.out)
    faces = [f for f in json.load(open(out_dir / 'plan.json'))['faces'] if f['stand']]
    done = set()
    if (out_dir / 'shots.jsonl').exists():
        done = {s['face'] for s in map(json.loads, open(out_dir / 'shots.jsonl')) if good(s)}
    left = [f for f in faces if (f['id'] in a.only.split(',')) if a.only] if a.only else [f for f in faces if f['id'] not in done]   # --only reshoots
    here = get('/api/nav')['pose']
    route, at = [], here[:2]
    while left:
        j = min(range(len(left)), key=lambda i: math.dist(left[i]['stand'][:2], at))
        f = left.pop(j); route.append(f); at = f['stand'][:2]
    print(len(route), 'faces to shoot', flush=True)
    log = open(out_dir / 'shots.jsonl', 'a')
    for k, f in enumerate(route):
        mv = get('/drive/status.json')['battery_mv']
        if mv < 10900:
            print('battery %.2f V: stopping' % (mv / 1000), flush=True); break
        x, y, th = f['stand']
        n = get('/api/nav')
        for _try in range(2):
            if math.dist(n['pose'][:2], (x, y)) > 0.08:
                post('/api/nav/goto', {'points': [[x, y]], 'vmax': 0.3}); n = wait_nav()
            if math.dist(n['pose'][:2], (x, y)) < 0.3:
                break
        if math.dist(n['pose'][:2], (x, y)) > 0.35:
            print('%d/%d %s: could not reach %s (at %s, %s: %s); skipped' % (k + 1, len(route), f['id'], f['stand'],
                  [round(v, 2) for v in n['pose']], n['state'], n['note'][:60]), flush=True)
            continue
        for _ in range(3):
            d = math.degrees(math.remainder(th - get('/api/nav')['pose'][2], 2 * math.pi))
            if abs(d) < 2:
                break
            post('/api/nav/turn', {'deg': d}); wait_nav(30)
        for _ in range(5):
            time.sleep(1.0)
            p0 = get('/api/nav')['pose']; jpg = get('/api/frame/color.jpg', raw=True); p1 = get('/api/nav')['pose']
            if math.hypot(p1[0] - p0[0], p1[1] - p0[1]) < 0.005 and abs(math.remainder(p1[2] - p0[2], 2 * math.pi)) < math.radians(0.3):
                break
        img = cv2.imdecode(np.frombuffer(jpg, np.uint8), cv2.IMREAD_GRAYSCALE)
        if img is not None and img.mean() < 45:
            try:
                urllib.request.urlopen('http://garage_lights.home/rpc/Switch.Set?id=0&on=true', timeout=5).read()
                print('  dark frame: lights on', flush=True); time.sleep(2.5)
                p0 = get('/api/nav')['pose']; jpg = get('/api/frame/color.jpg', raw=True); p1 = get('/api/nav')['pose']
            except OSError:
                pass
        (out_dir / (f['id'] + '.jpg')).write_bytes(jpg)
        cv_ = cover((np.array(f['A']), np.array(f['B'])), p1, cam_model())
        log.write(json.dumps({'face': f['id'], 'pose': p1, 'pose_before': p0, 'stand': f['stand'], 'cover': round(cv_, 2),
                              'nav': n['state'], 't': round(time.time(), 2)}) + '\n'); log.flush()
        print('%d/%d %s at %s (wanted %s): %s, cover %.2f, %.2f V' % (k + 1, len(route), f['id'], [round(v, 2) for v in p1],
              f['stand'], n['state'], cv_, mv / 1000), flush=True)
    print('done', flush=True)


# ---------- textures ----------
def texture(a):
    out_dir = Path(a.out)
    plan_ = {f['id']: f for f in json.load(open(out_dir / 'plan.json'))['faces']}
    shots = {}
    for l in open(out_dir / 'shots.jsonl'):
        s = json.loads(l)
        if good(s):
            shots[s['face']] = s                          # the last good shot of a face wins
    cm = cam_model()
    K, D = cm[0], cm[1]
    W, Hh = cm[4], cm[5]
    (out_dir / 'tex').mkdir(exist_ok=True)
    # undistort maps for the turned picture: turn back to raw, undistort, turn again
    m1, m2 = cv2.initUndistortRectifyMap(K, D, None, K, (W, Hh), cv2.CV_32FC1)
    faces = []
    for fid, s in shots.items():
        f = plan_[fid]
        img = cv2.imread(str(out_dir / (fid + '.jpg')))
        if img is None:
            continue
        raw = cv2.rotate(img, cv2.ROTATE_180)
        und = cv2.rotate(cv2.remap(raw, m1, m2, cv2.INTER_LINEAR), cv2.ROTATE_180)
        A, Bp = np.array(f['A']), np.array(f['B'])
        # as seen from in front: left end of the face is the one on the camera's left
        corners = [[*A, 0], [*Bp, 0], [*Bp, H_BOX], [*A, H_BOX]]
        uv, d = project(np.array(corners), s['pose'], cm, distort=False)
        if uv[1, 0] < uv[0, 0]:                           # make A the left end in the picture
            A, Bp = Bp, A
            corners = [[*A, 0], [*Bp, 0], [*Bp, H_BOX], [*A, H_BOX]]
            uv, d = project(np.array(corners), s['pose'], cm, distort=False)
        if (d <= 0.05).any():
            print(fid, 'face behind the camera; skipped'); continue
        tw, th = max(8, int(f['width'] * a.ppm)), int(H_BOX * a.ppm)
        dst = np.float32([[0, th - 1], [tw - 1, th - 1], [tw - 1, 0], [0, 0]])
        Hm = cv2.getPerspectiveTransform(np.float32(uv), dst)
        tex = cv2.warpPerspective(und, Hm, (tw, th), flags=cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT, borderValue=(0, 0, 0))
        cv2.imwrite(str(out_dir / 'tex' / (fid + '.jpg')), tex, [cv2.IMWRITE_JPEG_QUALITY, 85])
        faces.append({'id': fid, 'box': f['box'], 'img': fid + '.jpg', 'corners': corners, 'cover': s['cover'],
                      'pose': s['pose']})
        # a check picture: the face outline drawn on the photo
        chk = und.copy()
        cv2.polylines(chk, [np.int32(uv).reshape(-1, 1, 2)], True, (0, 255, 0), 2)
        cv2.imwrite(str(out_dir / 'tex' / (fid + '_check.jpg')), chk, [cv2.IMWRITE_JPEG_QUALITY, 80])
    json.dump(faces, open(out_dir / 'tex' / 'faces.json', 'w'), indent=1)
    print(len(faces), 'face textures in', out_dir / 'tex')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('cmd', choices=['plan', 'shoot', 'texture'])
    ap.add_argument('out')
    ap.add_argument('--allowed', default=None)
    ap.add_argument('--clear', type=float, default=0.45, help='m from the standpoint to every box')
    ap.add_argument('--panel', type=float, default=1.8, help='plan: faces longer than this (m) are split into panels')
    ap.add_argument('--oblique', type=float, default=65, help='plan: most degrees off square to look at a face')
    ap.add_argument('--only', default='', help='shoot: these face ids only, shot again even if done (comma list)')
    ap.add_argument('--ppm', type=float, default=600, help='texture: pixels per metre')
    ap.add_argument('--yard', action='store_true', help='plan: the outside cabinets, from the patio')
    a = ap.parse_args()
    global YARD, RES, GX0, GY0, GNX, GNY
    YARD = a.yard
    if YARD:
        RES, GX0, GY0, GNX, GNY = YARD_RASTER
    {'plan': plan, 'shoot': shoot, 'texture': texture}[a.cmd](a)


if __name__ == '__main__':
    main()
