#!/usr/bin/env python3
"""Photograph the outside cabinet faces square-on and cut each face out of its photo by measured
geometry, not by the map pose (Eric, 2026-12-04: the pose-placed textures of the yard were wrong
and partly black; square up to each cabinet, find its edges, strafe, then shoot).

    uv run -q --with numpy --with opencv-python-headless pis/tools/yard_faces.py loc
    uv run -q --with numpy --with opencv-python-headless pis/tools/yard_faces.py face OUT FID [--dist 1.0] [--nogo]
    uv run -q --with numpy --with opencv-python-headless pis/tools/yard_faces.py faces OUT   # OUT/tex/faces.json

Faces are the ones cabinet_photos.py plan --yard wrote (OUT/plan.json), or 'b04_3_p': the brown
cabinet's (tag 4) east face across the whole patio.

loc   Fits the robot's raw lidar scan (/api/state scan, base frame, 0.31 m up) to the outlines of
      the model's boxes and walls (slam/shop_model/model.json) by trimmed ICP from the navigator's
      pose, and re-ties SLAM's anchor so the navigator follows the fitted pose. Outside, SLAM drifts
      about 0.4 m along the patio; the boxes do not.
face  1. loc. 2. navigator goto a standpoint in front of the face (camera DIST from it, less if the
      patio is narrower), turn to face it. 3. Square up: fit a line to the scan points on the face,
      turn by its angle until within 1 deg; strafe so the camera is on the face's middle (within
      6 cm). 4. Grab the photo with the scan. 5. Edges: the face's ends from the model, placed on
      the measured face line, each moved to the strongest vertical edge in the picture within
      12 cm of it. 6. The texture: the face from the floor up to 36 in. or to the top of the picture
      (2 cm margin), whichever is lower, warped to a rectangle; nothing outside the photo, so no
      black. OUT/sq/FID.jpg (photo), FID_check.jpg (outline drawn), FID.json (geometry).
faces Writes OUT/tex/ (textures and faces.json, the face's top at the height photographed) for
      shop3d_export.py --tex.
"""
import argparse, json, math, sys, time, urllib.request
from pathlib import Path

import cv2, numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import cabinet_photos as C                                    # noqa: E402

B = 'http://golem.home'
H_BOX = 0.9144
ANG_TOL = 1.5                                                  # deg off square accepted (--ang-tol)
CAM_X = 0.202                                                 # forward camera, ahead of the centre (forwardcam_info)
XDQ = "/opt/xdrive_base/xdq vel -- %.3f %.3f %.3f %.2f"


def get(p, raw=False):
    for k in range(4):
        try:
            with urllib.request.urlopen(B + p, timeout=8) as r:
                b = r.read()
            return b if raw else json.loads(b)
        except Exception:
            if k == 3:
                raise
            time.sleep(0.5)


def post(p, body):
    for k in range(4):                                         # the sensor API stalls now and then outside
        try:
            r = urllib.request.Request(B + p, data=json.dumps(body).encode())
            return json.load(urllib.request.urlopen(r, timeout=10))
        except Exception:
            if k == 3:
                raise
            time.sleep(1.0)


def thor(cmd):
    import subprocess
    subprocess.run([str(HERE.parent / 'thor.sh'), cmd], capture_output=True, timeout=40)


def vel(vx, vy, w, secs):
    thor(XDQ % (vx, vy, w, secs)); time.sleep(secs + 0.6)


def wait_nav(t_max=90):
    t0, seen = time.time(), False
    while time.time() - t0 < t_max:
        n = get('/api/nav')
        if n['state'] in ('driving', 'turning', 'planning') or n['goal'] is not None:
            seen = True
        elif seen or time.time() - t0 > 4:
            return n
        time.sleep(0.4)
    return get('/api/nav')


# ---------- the model's outlines ----------
def segments():
    m = json.load(open(HERE.parent / 'slam' / 'shop_model' / 'model.json'))
    seg = []
    for b in m['boxes']:
        c = np.array(b['corners'], float)
        for k in range(len(c)):
            a_, b_ = c[k], c[(k + 1) % len(c)]
            # the north wall's inner face (x 2.46) cannot be seen from the patio; the fit matched the
            # wall's outer face (2.667) to it and put the robot 0.24 m south (tag 3, 2026-12-04)
            if b['name'].startswith('wall north') and max(a_[0], b_[0]) < 2.55:
                continue
            seg.append((a_, b_))
    return np.array([s[0] for s in seg]), np.array([s[1] for s in seg]), m


SA, SB, MODEL = segments()


def nearest_on_segments(P):
    """For points P (N,2): the nearest point on any model segment, and the distance."""
    d = SB - SA                                                 # (S,2)
    L2 = np.maximum((d ** 2).sum(1), 1e-9)
    t = np.clip(((P[:, None, :] - SA[None]) * d[None]).sum(2) / L2[None], 0, 1)   # (N,S)
    Q = SA[None] + t[..., None] * d[None]
    dist = np.linalg.norm(P[:, None, :] - Q, axis=2)
    j = dist.argmin(1)
    return Q[np.arange(len(P)), j], dist[np.arange(len(P)), j]


def crosswise_hits(P):
    """How many points lie within 8 cm of a segment running across the patio (along shop x): the
    cabinet ends, the brown cabinet's face. Those pin y; the long faces along the patio do not."""
    d = SB - SA
    L2 = np.maximum((d ** 2).sum(1), 1e-9)
    t = np.clip(((P[:, None, :] - SA[None]) * d[None]).sum(2) / L2[None], 0, 1)
    Q = SA[None] + t[..., None] * d[None]
    dist = np.linalg.norm(P[:, None, :] - Q, axis=2)
    j = dist.argmin(1); dd = dist[np.arange(len(P)), j]
    cross = np.abs(d[j, 0]) > np.abs(d[j, 1])
    return int(((dd < 0.08) & cross).sum())


def to_shop(pts, pose):
    x, y, th = pose; c, s = math.cos(th), math.sin(th)
    return np.c_[x + c * pts[:, 0] - s * pts[:, 1], y + s * pts[:, 0] + c * pts[:, 1]]


def to_base(pts, pose):
    x, y, th = pose; c, s = math.cos(th), math.sin(th)
    d = np.asarray(pts, float) - [x, y]
    return np.c_[c * d[:, 0] + s * d[:, 1], -s * d[:, 0] + c * d[:, 1]]


def scan_now():
    s = get('/api/state')
    return np.array(s['scan'], float), s.get('pose_map')


def icp(scan, pose, iters=30):
    pose = np.array(pose, float)
    pts = scan[(np.linalg.norm(scan, axis=1) > 0.25) & (np.linalg.norm(scan, axis=1) < 5.0)]
    for it in range(iters):
        P = to_shop(pts, pose)
        Q, d = nearest_on_segments(P)
        thr = 0.35 if it < 10 else 0.15
        k = d < thr
        if k.sum() < 20:
            return pose, 0, 9.9
        p, q = P[k], Q[k]
        pm, qm = p.mean(0), q.mean(0)
        H = (p - pm).T @ (q - qm)
        a = math.atan2(H[0, 1] - H[1, 0], H[0, 0] + H[1, 1])
        c, s = math.cos(a), math.sin(a)
        R = np.array([[c, -s], [s, c]])
        t = qm - R @ pm
        xy = R @ pose[:2] + t
        pose = np.array([xy[0], xy[1], pose[2] + a])
        if abs(a) < 1e-4 and np.linalg.norm(t + (R - np.eye(2)) @ pm) < 1e-4:
            break
    P = to_shop(pts, pose); _, d = nearest_on_segments(P); k = d < 0.15
    return pose, int(k.sum()), float(np.sqrt((d[k] ** 2).mean())) if k.any() else 9.9


def reanchor(pose):
    s = get('/api/state')['pose_map']
    rot = pose[2] - s[2]; c, si = math.cos(rot), math.sin(rot)
    body = {'x': pose[0] - (c * s[0] - si * s[1]), 'y': pose[1] - (si * s[0] + c * s[1]), 'rot': rot,
            'rms': 0.05, 'n': 1, 'count_from_x': 99.0}   # 99: count nothing (counting outside smeared walls over the patio, 2026-12-04)
    post('/api/grid/anchor', body)


def loc(quiet=False, keep_x=False):
    n = get('/api/nav'); scan, _ = scan_now()
    p0 = n['pose']
    best = None
    # SLAM drifts along the patio (shop y): try a few starts there, but never inside or near the door,
    # where the model's boxes repeat and a start 0.6 m off fitted a wrong place (2026-12-04)
    starts = (0.0,)        # along the patio the long faces do not pin y: extra starts slid it 0.3 m
    for dy in starts:
        p, k, rms = icp(scan, [p0[0], p0[1] + dy, p0[2]])
        if math.hypot(p[0] - p0[0], p[1] - p0[1]) > 0.5:
            continue
        if best is None or (k, -rms) > (best[1], -best[2]):
            best = (p, k, rms)
    if best is None:
        print('loc: no fit within 0.5 m of the navigator; keeping its pose', flush=True)
        return np.array(p0), 0, 9.9
    p, k, rms = best
    pts_ = scan[(np.linalg.norm(scan, axis=1) > 0.25) & (np.linalg.norm(scan, axis=1) < 5.0)]
    nx = crosswise_hits(to_shop(pts_, p))
    if nx < 25:                           # y only from a tag (below) or from enough crosswise faces
        p = np.array([p[0], p0[1], p[2]])
    elif not quiet:
        print('loc: %d points on crosswise faces: y from the fit (%+.2f m)' % (nx, p[1] - p0[1]), flush=True)
    if not quiet:
        print('loc: nav %s -> fit %s, %d points within 15 cm, rms %.3f m' % (
            [round(v, 3) for v in p0], [round(v, 3) for v in p], k, rms), flush=True)
    # along the patio: the brown cabinet (tag 4, taped at 37' 5" = shop y 10.640) closes its west end;
    # its range straight down the patio fixes y anywhere along it. (Eric's overlay box 18 has the face
    # at 10.43; the tape wins.) SLAM was 1.25 m short at y 8.8 (2026-12-04).
    if 2.2 < p[0] < 4.0:
        c_, s_ = math.cos(p[2]), math.sin(p[2])
        Ps = np.c_[c_ * scan[:, 0] - s_ * scan[:, 1], s_ * scan[:, 0] + c_ * scan[:, 1]]   # shop-oriented, robot-centred
        kk = (np.abs(Ps[:, 0]) < 0.3) & (Ps[:, 1] > 0.3)
        if kk.sum() >= 5:
            r = float(np.median(np.sort(Ps[kk, 1])[:8]))
            y_w = 10.640 - r
            if abs(y_w - p0[1]) < 0.5:          # (corrected once already; a nearer object reads short)
                if not quiet:
                    print('loc: brown cabinet %.2f m west: y %.2f (was %.2f)' % (r, y_w, p[1]), flush=True)
                p = np.array([p[0], y_w, p[2]])
    # along the patio: Eric's taped tags (3 on the wall, 4 on the brown cabinet), when one is near
    try:
        import wall_tags as WT
        TAGS = {3: (2.667, 2.029), 4: (2.667, 10.640)}
        img = cv2.imdecode(np.frombuffer(get('/api/frame/color.jpg', raw=True), np.uint8), 1)
        for t in WT.sightings(img, list(map(float, p))):
            if t['id'] in TAGS and t['range_m'] < 4.5:
                dx, dy = TAGS[t['id']][0] - t['shop'][0], TAGS[t['id']][1] - t['shop'][1]
                # at most 1 m: after the robot drove onto the tag 18 board its heading was 66 deg off and
                # a 1.5 m tag 'fix' put it inside box 19 (2026-12-04). (The tag's facing angle is no check:
                # small and oblique, it read 36 then 83 deg from the same place.)
                if math.hypot(dx, dy) < 1.0:
                    # x too when the tag is near straight ahead (bearing error small): along the green
                    # b03 row the lidar looks under the cabinets to their backs and the fit put the robot
                    # 0.7 m too far south; tag 4 showed it (2026-12-04)
                    ahead = abs(math.remainder(math.atan2(TAGS[t['id']][1] - p[1], TAGS[t['id']][0] - p[0]) - p[2], 2 * math.pi)) < math.radians(40)
                    p = np.array([p[0] + (dx if ahead else 0.0), p[1] + dy, p[2]])
                    keep_x = keep_x and not ahead
                    if not quiet:
                        print('loc: tag %d at %.1f m moves %sy by %+.2f m%s' % (t['id'], t['range_m'], 'x by %+.2f m, ' % dx if ahead else '', dy, ''), flush=True)
                break
    except Exception as e:
        print('loc: tag check failed', e)
    if keep_x:                                                # squaring up: x as the navigator has it (set from a tag)
        p = np.array([p0[0], p[1], p[2]])
    inside = p0[0] <= 2.95 and p0[1] < 3.0                    # the shop and its door (the shop ends at y 2.99)
    if inside:                                                # the shop localiser is better there
        return np.array(p0), k, rms
    if k >= 40 and rms < 0.10:
        # both: the navigator follows SLAM via the anchor north of x 2.55 and its own pose south of it;
        # correcting only one let them drift 1.8 m apart and the pose jumped on crossing (2026-12-04)
        reanchor(p)
        post('/api/nav/fit', {'x': float(p[0]), 'y': float(p[1]), 'rot': float(p[2])})
    return p, k, rms


# ---------- faces ----------
def face_def(out, fid):
    if fid == 'b04_3_p':                                      # the brown cabinet (tag 4) across the patio
        # to x 1.52: box 19 (x 0.81-1.52) stands in front of the rest of the face
        return {'id': fid, 'box': 4, 'A': [4.3, 10.43], 'B': [1.52, 10.43], 'width': 2.78}
    return {f['id']: f for f in json.load(open(Path(out) / 'plan.json'))['faces']}[fid]


def outward(f):
    A, Bp = np.array(f['A']), np.array(f['B'])
    t = (Bp - A) / np.linalg.norm(Bp - A); n = np.array([t[1], -t[0]])
    ctr = np.mean(MODEL['boxes'][f['box']]['corners'], 0)
    if np.dot(n, (A + Bp) / 2 - ctr) < 0:
        n = -n
    return A, Bp, n


def fit_face_line(scan, A_b, B_b, ext=1.5):
    """The cabinet row's front near the face (base frame): RANSAC line through the scan points within
    0.4 m of the face's expected line, from `ext` m before it to `ext` m past it. A single panel can
    straddle a tarp and a cabinet front at different depths and the fit flipped between them
    (2026-12-04); the whole row's dominant front is what to square up to.
    Returns (point near the face, unit dir A->B, inliers on the face itself) or None."""
    t = (B_b - A_b) / np.linalg.norm(B_b - A_b); nrm = np.array([-t[1], t[0]])
    L = np.linalg.norm(B_b - A_b)
    rel = scan - A_b
    along = rel @ t; off = rel @ nrm
    k = (along > -ext) & (along < L + ext) & (np.abs(off) < 0.4)
    P = scan[k]
    if len(P) < 8:
        return None
    rng = np.random.default_rng(0); best, bi = None, None
    for _ in range(300):
        a, b = P[rng.choice(len(P), 2, replace=False)]
        d = b - a; ln = np.linalg.norm(d)
        if ln < 0.3:
            continue
        d = d / ln
        if abs(np.dot(d, t)) < 0.9:                       # within 25 deg of the expected direction
            continue
        r = np.abs((P - a) @ np.array([-d[1], d[0]]))
        inl = r < 0.03
        if best is None or inl.sum() > bi.sum():
            best, bi = (a, d), inl
    if best is None or bi.sum() < 8:
        return None
    Q = P[bi]; m = Q.mean(0); _, _, vt = np.linalg.svd(Q - m); d = vt[0]
    if np.dot(d, t) < 0:
        d = -d
    on_face = ((Q - A_b) @ t > 0) & ((Q - A_b) @ t < L)
    mid = (A_b + B_b) / 2
    m = m + d * np.dot(mid - m, d)                          # the point on the line nearest the face middle
    return m, d, int(on_face.sum())


def standpoint(A, Bp, n, dist, shift=0.0):
    """Robot centre on the face's normal, camera `dist` from it if there is room (0.27 m from every
    model segment), else as far as there is."""
    t = (Bp - A) / np.linalg.norm(Bp - A)
    mid = (A + Bp) / 2 + t * shift                            # off the middle, to keep off a wet spot
    best = None
    for dc in np.arange(dist, 0.35, -0.02):
        c = mid + n * (dc + CAM_X)
        _, d = nearest_on_segments(c[None])
        if d[0] >= 0.27:
            best = (c, dc); break
    return best


def square_up(f, A, Bp, n, log, shift=0.0, lat_tol=0.06, dist=None):
    """Square by the model fit's heading (Eric's boxes run along the shop axes; ~250 points and the long
    wall); the cabinet row's own line is logged as a check and used for the face distance when it is
    sane. A panel's own line flipped between a tarp and a cabinet front (+-4 deg), and in a recess or
    beside a protruding cabinet it picks the wrong thing entirely (2026-12-04)."""
    want = math.atan2(-n[1], -n[0])
    fl = None
    strafed = 0.0
    for it in range(10):
        pose, k, rms = loc(quiet=True, keep_x=True)
        scan, _ = scan_now()
        A_b, B_b = to_base(np.array([A, Bp]), pose)
        fl = fit_face_line(scan, A_b, B_b)
        line_deg = None
        if fl is not None:
            m, d, npt = fl
            line_deg = math.degrees(math.atan2(-d[0], d[1]) if d[1] > 0 else math.atan2(d[0], -d[1]))
            if abs(line_deg) > 12:                            # not this face: ignore it
                fl = None
        ang = math.remainder(want - pose[2], 2 * math.pi)
        mid_b = (A_b + B_b) / 2 + (B_b - A_b) / np.linalg.norm(B_b - A_b) * shift
        lat = mid_b[1] - 0.014                                # camera's y offset
        # the camera's distance to the row as the lidar measures it (the model pose was 0.4 m off in
        # front of the b03 row and b03_0_1 came out 0.56 m from the face, its top half missing, 2026-12-04)
        cam_d = None
        if fl is not None:
            m_, d_ = fl[0], fl[1]
            cam_d = abs(m_[0] * d_[1] - m_[1] * d_[0]) - CAM_X
        log.append({'it': it, 'pose': pose.tolist(), 'icp_n': k, 'icp_rms': rms, 'line_deg': line_deg,
                    'heading_err_deg': math.degrees(ang), 'lat': lat, 'cam_d': cam_d})
        print('  it %d: heading off square %.1f deg (row line %s), off centre %+.2f m, camera %s m from the row (icp %d pts, %.3f)' % (
            it, math.degrees(ang), 'none' if line_deg is None else '%.1f' % line_deg, lat,
            'none' if cam_d is None else '%.2f' % cam_d, k, rms), flush=True)
        far = 0.0 if (dist is None or cam_d is None) else cam_d - dist
        if abs(math.degrees(ang)) <= ANG_TOL and abs(lat) <= lat_tol and abs(far) <= 0.08:
            return pose, fl
        if abs(math.degrees(ang)) > ANG_TOL:
            w = (0.4 if abs(ang) > math.radians(15) else 0.2) * (1 if ang > 0 else -1)   # 0.2 rad/s: within 1-2 deg
            vel(0, 0, w, max(0.1, abs(ang) / abs(w)))
            continue
        if abs(far) > 0.08:                                  # forward or back to the asked distance
            mv = max(-0.5, min(0.5, far))
            vel(0.2 * (1 if mv > 0 else -1), 0, 0, max(0.25, abs(mv) / 0.2))
            continue
        # The navigator put the robot here; an offset bigger than that is the fit sliding along the
        # row (in front of the green b03 row the lidar looks under the cabinets): b03_0_1 read -1.09 m,
        # strafed after it and ended 0.6 m south of the patio line (2026-12-04). Small steps, 0.45 m in all.
        step = max(-0.15, min(0.15, lat))
        if abs(strafed + step) > 0.45:
            print('  strafed %.2f m already and still %+.2f m off: the fit, not the robot' % (strafed, lat), flush=True)
            if abs(math.degrees(ang)) <= ANG_TOL and abs(lat) <= 0.12:  # square, near enough: the cut snaps the ends
                return pose, fl
            break
        strafed += step
        # strafe: bursts below 0.15 m/s or 0.25 s do not turn the wheels on the patio
        v = 0.35 if abs(step) > 0.12 else 0.25
        vel(0, v * (1 if step > 0 else -1), 0, max(0.25, abs(step) / v * 0.8))
    return pose, 'unsquared'


def edges_in_image(und, uvA, uvB, top_v, bot_v):
    """Strongest vertical edge column near each projected end (+-search px), between the face's rows."""
    g = cv2.cvtColor(und, cv2.COLOR_BGR2GRAY).astype(np.float32)
    sx = np.abs(cv2.Sobel(g, cv2.CV_32F, 1, 0, ksize=3))
    sy = np.abs(cv2.Sobel(g, cv2.CV_32F, 0, 1, ksize=3))
    vert = np.clip(sx - sy, 0, None)
    r0, r1 = int(max(0, min(top_v, bot_v))), int(min(und.shape[0] - 1, max(top_v, bot_v)))
    if r1 - r0 < 20:
        return None, None
    prof = vert[r0:r1].mean(0)
    prof = np.convolve(prof, np.ones(5) / 5, 'same')
    out = []
    for u0, srch in uvA, uvB:
        a, b = int(max(2, u0 - srch)), int(min(und.shape[1] - 3, u0 + srch))
        if b - a < 5:
            out.append(None); continue
        seg = prof[a:b]; j = int(seg.argmax())
        strong = seg[j] > 2.0 * np.median(prof) and seg[j] > 6
        out.append(a + j if strong else None)
    return out


def shoot_face(a):
    out = Path(a.out); (out / 'sq').mkdir(parents=True, exist_ok=True)
    f = face_def(out, a.fid)
    A, Bp, n = outward(f)
    log = []
    if not a.nogo:
        # along the patio only a tag fixes y: look at the nearer one (3 on the wall, 4 on the brown cabinet)
        p0 = get('/api/nav')['pose']
        if not (p0[0] <= 2.95 and p0[1] < 3.0):
            tag = (2.667, 2.029) if p0[1] < 6.3 else (2.667, 10.640)
            d = math.degrees(math.remainder(math.atan2(tag[1] - p0[1], tag[0] - p0[0]) - p0[2], 2 * math.pi))
            if abs(d) > 5:
                post('/api/nav/turn', {'deg': d}); wait_nav(30); time.sleep(1.0)
        loc()
        sp = standpoint(A, Bp, n, a.dist, a.shift)
        if sp is None:
            print('no room in front of', a.fid); return
        c, dc = sp
        print('%s: stand %s, camera %.2f m from the face' % (a.fid, np.round(c, 2).tolist(), dc), flush=True)
        post('/api/nav/goto', {'points': [[float(c[0]), float(c[1])]], 'vmax': 0.25}); nv = wait_nav(120)
        print('  nav: %s %s at %s' % (nv['state'], nv['note'][:50], [round(v, 2) for v in nv['pose']]), flush=True)
        if math.dist(nv['pose'][:2], c) > 0.35:
            print('  not at the standpoint: no shot', flush=True); return
        want = math.atan2(-n[1], -n[0])
        d = math.degrees(math.remainder(want - get('/api/nav')['pose'][2], 2 * math.pi))
        if abs(d) > 3:
            post('/api/nav/turn', {'deg': d}); wait_nav(30)
    pose, fl = square_up(f, A, Bp, n, log, a.shift, a.lat_tol, a.dist)
    if isinstance(fl, str):
        print('  did not square up: no shot', flush=True); return
    time.sleep(1.2)
    jpg = get('/api/frame/color.jpg', raw=True); scan, _ = scan_now()
    (out / 'sq' / (a.fid + '.jpg')).write_bytes(jpg)
    np.save(out / 'sq' / (a.fid + '_scan.npy'), scan)
    json.dump({'face': f, 'pose': list(map(float, pose)), 'log': log,
               'line': None if fl is None else [fl[0].tolist(), fl[1].tolist(), fl[2]]},
              open(out / 'sq' / (a.fid + '.json'), 'w'), indent=1)
    print('  shot', out / 'sq' / (a.fid + '.jpg'), flush=True)
    cut(out, a.fid)


def cut(out, fid, ppm=600):
    """The face out of its square-on photo: corners from the measured line, ends snapped to edges."""
    j = json.load(open(out / 'sq' / (fid + '.json')))
    f = j['face']; pose = j['pose']
    A, Bp, n = outward(f)
    cm = C.cam_model(); K, D, W, Hh = cm[0], cm[1], cm[4], cm[5]
    img = cv2.imread(str(out / 'sq' / (fid + '.jpg')))
    raw = cv2.rotate(img, cv2.ROTATE_180)
    m1, m2 = cv2.initUndistortRectifyMap(K, D, None, K, (W, Hh), cv2.CV_32FC1)
    und = cv2.rotate(cv2.remap(raw, m1, m2, cv2.INTER_LINEAR), cv2.ROTATE_180)
    A_b, B_b = to_base(np.array([A, Bp]), pose)
    if j['line']:                                             # put the ends on the measured face line
        m, d = np.array(j['line'][0]), np.array(j['line'][1])
        A_b = m + d * np.dot(A_b - m, d); B_b = m + d * np.dot(B_b - m, d)
    I = (0.0, 0.0, 0.0)
    P3 = lambda q, z: [q[0], q[1], z]
    dist_cam = float(np.linalg.norm((A_b + B_b) / 2 - [CAM_X, 0.014]))
    ztop = H_BOX
    # the top of the picture at the face: lower ztop until both top corners are inside (2 cm margin)
    for z in np.arange(H_BOX, 0.2, -0.01):
        uv, dd = C.project(np.array([P3(A_b, z), P3(B_b, z)]), I, cm, distort=False)
        if (uv[:, 1] > 6).all():
            ztop = max(0.2, z - 0.02); break
    corners_b = np.array([P3(A_b, 0), P3(B_b, 0), P3(B_b, ztop), P3(A_b, ztop)])
    uv, dd = C.project(corners_b, I, cm, distort=False)
    if uv[1, 0] < uv[0, 0]:                                   # A on the picture's left
        A, Bp, A_b, B_b = Bp, A, B_b, A_b
        corners_b = np.array([P3(A_b, 0), P3(B_b, 0), P3(B_b, ztop), P3(A_b, ztop)])
        uv, dd = C.project(corners_b, I, cm, distort=False)
    # snap each end to the strongest vertical edge within 12 cm (in pixels at the face's distance)
    srch = 0.12 * K[0, 0] / max(dist_cam, 0.3)
    eL, eR = edges_in_image(und, (uv[0, 0], srch), (uv[1, 0], srch), uv[3, 1], uv[0, 1])
    snapped = []
    for idx, e in ((0, eL), (1, eR)):
        if e is not None:
            du = e - uv[idx, 0]
            uv[idx, 0] += du; uv[3 - idx, 0] += du if idx == 0 else 0
            if idx == 1:
                uv[2, 0] += du
            snapped.append(round(float(du) / K[0, 0] * dist_cam, 3))
        else:
            snapped.append(None)
    # keep inside the picture: clip the sides (the texture then covers less width, never black)
    uv[:, 0] = np.clip(uv[:, 0], 0, W - 1); uv[:, 1] = np.clip(uv[:, 1], 0, Hh - 1)
    w_m = float(np.linalg.norm(Bp - A))
    tw, th = max(8, int(w_m * ppm)), max(8, int(ztop * ppm))
    dst = np.float32([[0, th - 1], [tw - 1, th - 1], [tw - 1, 0], [0, 0]])
    Hm = cv2.getPerspectiveTransform(np.float32(uv), dst)
    tex = cv2.warpPerspective(und, Hm, (tw, th), flags=cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)
    cv2.imwrite(str(out / 'sq' / (fid + '_tex.jpg')), tex, [cv2.IMWRITE_JPEG_QUALITY, 88])
    chk = und.copy()
    cv2.polylines(chk, [np.int32(uv).reshape(-1, 1, 2)], True, (0, 255, 0), 3)
    cv2.imwrite(str(out / 'sq' / (fid + '_check.jpg')), chk, [cv2.IMWRITE_JPEG_QUALITY, 80])
    j.update({'ztop': round(float(ztop), 3), 'snap_m': snapped, 'cam_dist': round(dist_cam, 3),
              'A': list(map(float, A)), 'B': list(map(float, Bp))})
    json.dump(j, open(out / 'sq' / (fid + '.json'), 'w'), indent=1)
    print('  %s: camera %.2f m from the face, textured to %.2f m up, edges moved %s m' % (fid, dist_cam, ztop, snapped), flush=True)


def faces(a):
    out = Path(a.out); (out / 'tex').mkdir(exist_ok=True)
    res = []
    for p in sorted((out / 'sq').glob('*.json')):
        j = json.load(open(p)); fid = p.stem
        if 'ztop' not in j:
            continue
        A, Bp, z = j['A'], j['B'], j['ztop']
        img = cv2.imread(str(out / 'sq' / (fid + '_tex.jpg')))
        cv2.imwrite(str(out / 'tex' / (fid + '.jpg')), img, [cv2.IMWRITE_JPEG_QUALITY, 88])
        res.append({'id': fid, 'box': j['face']['box'], 'img': fid + '.jpg',
                    'corners': [[*A, 0], [*Bp, 0], [*Bp, z], [*A, z]], 'pose': j['pose']})
    json.dump(res, open(out / 'tex' / 'faces.json', 'w'), indent=1)
    print(len(res), 'faces ->', out / 'tex' / 'faces.json')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('cmd', choices=['loc', 'face', 'cut', 'faces'])
    ap.add_argument('out', nargs='?')
    ap.add_argument('fid', nargs='?')
    ap.add_argument('--dist', type=float, default=1.0, help='camera to face, m (less where the patio is narrower)')
    ap.add_argument('--shift', type=float, default=0.0, help='stand this far along the face (A to B) from its middle, m')
    ap.add_argument('--lat-tol', type=float, default=0.06, help='m off centre accepted')
    ap.add_argument('--nogo', action='store_true', help='square up from here, no goto')
    ap.add_argument('--ang-tol', type=float, default=1.5, help='deg off square accepted (3 where the face is not straight)')
    a = ap.parse_args()
    global ANG_TOL
    ANG_TOL = a.ang_tol
    if a.cmd == 'loc':
        loc()
    elif a.cmd == 'face':
        shoot_face(a)
    elif a.cmd == 'cut':
        cut(Path(a.out), a.fid)
    else:
        faces(a)


if __name__ == '__main__':
    main()
