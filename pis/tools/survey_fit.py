#!/usr/bin/env python3
"""Where the robot found the datum marks, against where Eric measured them (pis/slam/datums.md).

    uv run --with numpy --with opencv-python-headless pis/tools/survey_fit.py LOG.jsonl MAP_NAME [OUT_PREFIX]

LOG.jsonl from pis/tools/survey_log.py (sightings in the SLAM map frame); MAP_NAME a saved SLAM map in
pis/slam/maps (from explore_map.py --name). Steps:

  1. Each tag: one position from its sightings (median; near sightings only when there are any,
     because a 155 mm tag posed from 10 m away is good to a few tens of cm at best).
     Floor dots and floor tags: sightings clustered within 0.25 m.
  2. The SLAM map frame tied to the shop frame by a rigid fit (turn + shift, no scale) to the
     tags whose positions were measured by tape. Each measured mark's leftover is its disagreement.
  Floor-camera dots not near a measured dot are left out unless --all-dots (the detector takes
  specks of rough concrete for dots outside).
  3. A picture, south up and west right like the web page, 1 m grid: the SLAM map, measured marks
     as hollow rings, found marks filled, joined by a line; and a JSON of the same.
"""
import json, math, sys
from pathlib import Path

import cv2, numpy as np

HERE = Path(__file__).resolve().parent
MAPS = HERE.parent / 'slam' / 'maps'

# Shop frame (x north, y west, m), from pis/slam/datums.md (Eric's tape, 2026-12-02).
MEASURED_TAGS = {2: (2.5, -0.765), 3: (2.5, 2.029), 4: (2.5, 10.640), 5: (-1.361, -0.028),
                 6: (-1.005, 2.283), 7: (-3.215, 1.724)}
MEASURED_FLOOR_TAGS = {14: (-0.699, -0.173)}
MEASURED_DOTS = {1: (2.5, 4.518), 2: (2.5, 6.906), 3: (2.5, 9.065)}
# Ceiling tags: placed by the lidar localiser inside the shop (pis/tools/ceiling_survey.py), good to ~2 cm.
CEIL = json.load(open(HERE.parent / 'slam' / 'ceiling_tags.json'))
MEASURED_CEILING = {int(k): (v['x'], v['y']) for k, v in CEIL['tags'].items()}
# Eric's zero lines (datums.md): the chalk line (east-west zero) at shop y = -0.765, running along x;
# the yard door threshold (north-south zero) at shop x = 2.5, carried west along the outside wall.
ZERO_LINES = [('east-west zero (chalk line)', (-4.0, -0.765), (2.5, -0.765)),
              ('north-south zero (threshold)', (2.5, -1.5), (2.5, 12.0))]


def ceiling_map(pose, ray):
    """A ceiling tag's map position from one sighting (camera mount from ceiling_tags.json)."""
    D = CEIL['ceiling_m'] - CEIL['camera_height_m']
    yaw = math.radians(CEIL['camera_yaw_deg'])
    u, v = ray[0] * D, (-ray[1] if CEIL['mirrored'] else ray[1]) * D
    fwd, left = math.cos(yaw) * u - math.sin(yaw) * v + 0.06, math.sin(yaw) * u + math.cos(yaw) * v
    x, y, th = pose
    return [x + math.cos(th) * fwd - math.sin(th) * left, y + math.sin(th) * fwd + math.cos(th) * left]


def cluster(points, r=0.25):
    groups = []
    for p in points:
        for g in groups:
            if math.hypot(p[0] - g['c'][0], p[1] - g['c'][1]) < r:
                g['pts'].append(p); g['c'] = np.median(g['pts'], axis=0); break
        else:
            groups.append({'pts': [p], 'c': np.array(p, float)})
    return [(g['c'], len(g['pts'])) for g in groups]


def rigid(src, dst):
    """R, t with dst ~ R src + t (2-D, no scale)."""
    src, dst = np.asarray(src, float), np.asarray(dst, float)
    ms, md = src.mean(0), dst.mean(0)
    U, _, Vt = np.linalg.svd((src - ms).T @ (dst - md))
    R = (U @ Vt).T
    if np.linalg.det(R) < 0:
        Vt[-1] *= -1; R = (U @ Vt).T
    return R, md - R @ ms


def similar(src, dst):
    """s, R, t with dst ~ s R src + t."""
    src, dst = np.asarray(src, float), np.asarray(dst, float)
    ms, md = src.mean(0), dst.mean(0); A, B = src - ms, dst - md
    U, S, Vt = np.linalg.svd(A.T @ B); R = (U @ Vt).T
    if np.linalg.det(R) < 0:
        Vt[-1] *= -1; R = (U @ Vt).T; S[-1] *= -1
    s = S.sum() / (A ** 2).sum()
    return s, R, md - s * R @ ms


def checks(names, src, dst):
    """Each measured mark against fits to all, and to all the others (leave one out)."""
    src, dst = np.asarray(src, float), np.asarray(dst, float)
    if len(src) < 3:
        return []
    R, t = rigid(src, dst); s_, Rs, ts = similar(src, dst)
    print('fits over %d marks: rigid rms %.2f m; with scale x%.3f rms %.2f m' % (
        len(src), np.sqrt(np.mean(np.sum((src @ R.T + t - dst) ** 2, 1))), s_,
        np.sqrt(np.mean(np.sum((s_ * src @ Rs.T + ts - dst) ** 2, 1)))))
    out = []
    for k, n in enumerate(names):
        keep = [j for j in range(len(src)) if j != k]
        r = {'mark': n, 'all_rigid': float(np.linalg.norm(R @ src[k] + t - dst[k])),
             'all_scaled': float(np.linalg.norm(s_ * Rs @ src[k] + ts - dst[k]))}
        if len(keep) >= 2:
            R1, t1 = rigid(src[keep], dst[keep]); r['loo_rigid'] = float(np.linalg.norm(R1 @ src[k] + t1 - dst[k]))
            p1 = R1 @ src[k] + t1; r['loo_rigid_says'] = [round(float(p1[0]), 3), round(float(p1[1]), 3)]
        if len(keep) >= 3:
            s1, R1, t1 = similar(src[keep], dst[keep]); r['loo_scaled'] = float(np.linalg.norm(s1 * R1 @ src[k] + t1 - dst[k]))
        print('  %-14s all: %.2f / %.2f m   others only: %s / %s m' % (n, r['all_rigid'], r['all_scaled'],
              '%.2f' % r['loo_rigid'] if 'loo_rigid' in r else '-', '%.2f' % r['loo_scaled'] if 'loo_scaled' in r else '-'))
        out.append(r)
    return out


def main():
    log, name = sys.argv[1], sys.argv[2]
    out = Path(sys.argv[3]) if len(sys.argv) > 3 and not sys.argv[3].startswith('--') else Path(log.split(',')[0]).with_suffix('')
    rec = [json.loads(l) for lg in log.split(',') for l in open(lg) if l.strip()]
    # 1. tags on walls
    walls = {}
    for r in rec:
        if r['kind'] == 'wall':
            walls.setdefault(r['id'], []).append(r)
    found = {}
    for i, v in walls.items():
        near = [s for s in v if s['range_m'] < 4.0] or v
        best = min(s['range_m'] for s in v)
        near = [s for s in near if s['range_m'] < max(4.0, best * 1.3)]
        p = np.median([s['map'] for s in near], axis=0)
        found[i] = {'map': p, 'n': len(v), 'n_used': len(near), 'nearest_m': round(best, 2),
                    'height_m': round(float(np.median([s['height_m'] for s in near])), 2),
                    'spread_m': round(float(np.median([math.hypot(*(np.array(s['map']) - p)) for s in near])), 3)}
    floor_tags, dots, lines = {}, [], []
    for r in rec:
        if r['kind'] == 'floor':
            for t in r['tags']:
                floor_tags.setdefault((t['family'], t['id']), []).append(t['map'])
            dots += [d['map'] for d in r['dots']]
            lines += [l['map'] for l in r['lines']]
    dot_groups = [(c, n) for c, n in cluster(dots) if n >= 2]
    ceil = {}
    for r in rec:
        if r['kind'] == 'ceiling':
            for t in r['tags']:
                if t.get('ray'):
                    ceil.setdefault(t['id'], []).append(ceiling_map(r['pose_map'], t['ray']))

    # 2. map -> shop
    pairs = [(found[i]['map'], MEASURED_TAGS[i]) for i in MEASURED_TAGS if i in found]
    pairs += [(np.median(v, axis=0), MEASURED_CEILING[i]) for i, v in ceil.items() if i in MEASURED_CEILING and len(v) >= 3]
    pairs += [(np.median(v, axis=0), MEASURED_FLOOR_TAGS[i]) for (fam, i), v in floor_tags.items() if fam == '36h11' and i in MEASURED_FLOOR_TAGS]
    if len(pairs) >= 2:
        R, t = rigid([p[0] for p in pairs], [p[1] for p in pairs])
        how = 'fit to %d measured tags' % len(pairs)
    else:
        R, t = np.eye(2), np.zeros(2)
        how = 'NOT tied to the shop: fewer than two measured tags found; positions are in the SLAM map frame'
    S = lambda p: R @ np.asarray(p, float) + t
    print(how, '; turn %.1f deg' % math.degrees(math.atan2(R[1, 0], R[0, 0])))

    rows = []
    for i in sorted(set(found) | set(MEASURED_TAGS)):
        f, m = found.get(i), MEASURED_TAGS.get(i)
        row = {'mark': 'tag %d (25h9)' % i, 'measured_shop': m}
        if f:
            s = S(f['map'])
            row.update(found_shop=[round(float(s[0]), 3), round(float(s[1]), 3)], sightings=f['n'], nearest_m=f['nearest_m'],
                       height_m=f['height_m'], spread_m=f['spread_m'])
            if m:
                row['off_m'] = round(math.hypot(s[0] - m[0], s[1] - m[1]), 3)
        rows.append(row)
    for (fam, i), v in sorted(floor_tags.items()):
        s = S(np.median(v, axis=0)); m = MEASURED_FLOOR_TAGS.get(i) if fam == '36h11' else None
        row = {'mark': 'floor tag %d (%s)' % (i, fam), 'measured_shop': m, 'found_shop': [round(float(s[0]), 3), round(float(s[1]), 3)], 'sightings': len(v)}
        if m:
            row['off_m'] = round(math.hypot(s[0] - m[0], s[1] - m[1]), 3)
        rows.append(row)
    for i in sorted(set(ceil) | set(MEASURED_CEILING)):
        v, m = ceil.get(i), MEASURED_CEILING.get(i)
        row = {'mark': 'ceiling tag %d' % i, 'measured_shop': m}
        if v:
            s_ = S(np.median(v, axis=0))
            row.update(found_shop=[round(float(s_[0]), 3), round(float(s_[1]), 3)], sightings=len(v))
            if m:
                row['off_m'] = round(math.hypot(s_[0] - m[0], s_[1] - m[1]), 3)
        rows.append(row)
    used = set()
    for k, m in MEASURED_DOTS.items():
        cand = [(math.hypot(*(S(c) - m)), j) for j, (c, n) in enumerate(dot_groups) if j not in used]
        row = {'mark': 'white dot %d' % k, 'measured_shop': m}
        if cand and min(cand)[0] < 1.0:
            d, j = min(cand); used.add(j); s = S(dot_groups[j][0])
            row.update(found_shop=[round(float(s[0]), 3), round(float(s[1]), 3)], sightings=dot_groups[j][1], off_m=round(d, 3))
        rows.append(row)
    for j, (c, n) in enumerate(dot_groups):
        if j not in used and n >= 4 and '--all-dots' in sys.argv:
            s = S(c); rows.append({'mark': 'white dot (not in the list)', 'measured_shop': None, 'found_shop': [round(float(s[0]), 3), round(float(s[1]), 3)], 'sightings': n})
    for r in rows:
        print('%-28s measured %-18s found %-18s %s' % (r['mark'], r['measured_shop'], r.get('found_shop', '-'),
              ('off %.2f m' % r['off_m']) if 'off_m' in r else ''))

    # Checks over every measured mark found (tags and dots), map frame against tape.
    nm, sm, dm = [], [], []
    for r in rows:
        if r.get('measured_shop') and r.get('found_shop'):
            nm.append(r['mark'].replace(' (25h9)', '')); dm.append(r['measured_shop'])
            sm.append(R.T @ (np.array(r['found_shop']) - t))
    print('(rigid / with scale; "others only" = fitted without that mark: a big number there is a mark that disagrees with the rest)')
    loo = checks(nm, sm, dm)

    # 3. picture: shop frame, south up (row grows with x), west right (col grows with y)
    meta = json.load(open(MAPS / f'{name}.json'))
    mimg = cv2.imread(str(MAPS / f'{name}.png'), cv2.IMREAD_GRAYSCALE)
    h, w = mimg.shape
    corners = [(meta['origin'][0] + c * meta['res'], meta['origin'][1] + r * meta['res']) for c in (0, w) for r in (0, h)]
    pts = np.array([S(p) for p in corners] + [r['measured_shop'] for r in rows if r['measured_shop']])
    PX = 60                                           # pixels a metre
    x0, y0 = pts[:, 0].min() - 0.8, pts[:, 1].min() - 0.8
    x1, y1 = pts[:, 0].max() + 0.8, pts[:, 1].max() + 0.8
    H, W = int((x1 - x0) * PX), int((y1 - y0) * PX)
    # pixel (c, r) of the map png -> map (mx, my) -> shop (sx, sy) -> canvas (col, row)
    A_m = np.array([[meta['res'], 0, meta['origin'][0] + 0.5 * meta['res']],
                    [0, -meta['res'], meta['origin'][1] + (h - 0.5) * meta['res']], [0, 0, 1]])
    A_s = np.eye(3); A_s[:2, :2], A_s[:2, 2] = R, t
    A_c = np.array([[0, PX, -y0 * PX], [PX, 0, -x0 * PX], [0, 0, 1]])
    M = (A_c @ A_s @ A_m)[:2]
    canvas = cv2.warpAffine(mimg, M, (W, H), flags=cv2.INTER_NEAREST, borderValue=128)
    img = cv2.cvtColor(canvas, cv2.COLOR_GRAY2BGR)
    cv = lambda p: (int(round((p[1] - y0) * PX)), int(round((p[0] - x0) * PX)))
    for gx in range(int(math.floor(x0)), int(math.ceil(x1)) + 1):
        cv2.line(img, cv((gx, y0)), cv((gx, y1)), (200, 170, 140), 1)
    for gy in range(int(math.floor(y0)), int(math.ceil(y1)) + 1):
        cv2.line(img, cv((x0, gy)), cv((x1, gy)), (200, 170, 140), 1)
    for lab, a, b in ZERO_LINES:
        a, b = np.array(a), np.array(b); L = np.linalg.norm(b - a)
        for k in np.arange(0, L, 0.3):
            cv2.line(img, cv(a + (b - a) * k / L), cv(a + (b - a) * min(k + 0.18, L) / L), (0, 140, 255), 2)
        q = cv(a + (b - a) * 0.15)
        cv2.putText(img, lab, (q[0] + 6, q[1] + 16), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 110, 230), 1)
    for a, b in lines:
        cv2.line(img, cv(S(a)), cv(S(b)), (255, 200, 0), 2)
    for r in rows:
        col = (200, 0, 200) if 'ceiling' in r['mark'] else (40, 40, 220) if 'tag' in r['mark'] else (0, 160, 0)
        lab = r['mark'].replace(' (25h9)', '').replace('white ', '').replace(' (not in the list)', '?')
        if r['measured_shop'] and r.get('found_shop'):
            cv2.line(img, cv(r['measured_shop']), cv(r['found_shop']), col, 1)
        if r['measured_shop']:
            cv2.circle(img, cv(r['measured_shop']), 9, col, 2)
        if r.get('found_shop'):
            cv2.circle(img, cv(r['found_shop']), 6, col, -1)
        p = cv(r.get('found_shop') or r['measured_shop'])
        cv2.putText(img, lab, (p[0] + 10, p[1] - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 0, 0), 3)
        cv2.putText(img, lab, (p[0] + 10, p[1] - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.45, col, 1)
    # compass: south up, west right
    cx, cy = 50, 50
    for txt, dx, dy in (('S', 0, -30), ('N', 0, 38), ('W', 32, 5), ('E', -42, 5)):
        cv2.putText(img, txt, (cx + dx - 5, cy + dy), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (30, 30, 30), 2)
    cv2.arrowedLine(img, (cx, cy - 15), (cx, cy + 22), (40, 40, 220), 2, tipLength=0.3)
    cv2.putText(img, 'ring: measured by tape   dot: found by the robot   1 m grid   ' + how,
                (10, H - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 0, 0), 1)
    # table beside the map
    tw = 560
    tab = np.full((max(H, 40 + 22 * (len(rows) + 4)), tw, 3), 255, np.uint8)
    cv2.putText(tab, 'mark            tape (x, y)        robot (x, y)       off', (10, 26), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 0, 0), 1)
    yy = 50
    for r in rows:
        f_ = lambda p: '(%5.2f, %5.2f)' % tuple(p) if p else '      -       '
        txt = '%-15s %s   %s   %s' % (r['mark'].replace(' (25h9)', '').replace(' (not in the list)', ' ?')[:15], f_(r['measured_shop']),
                                    f_(r.get('found_shop')), ('%.2f m' % r['off_m']) if 'off_m' in r else '')
        cv2.putText(tab, txt, (10, yy), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (0, 0, 0), 1); yy += 22
    cv2.putText(tab, 'shop frame, m: x north, y west. off = robot vs tape.', (10, yy + 14), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (90, 90, 90), 1)
    if tab.shape[0] > img.shape[0]:
        img = np.vstack([img, np.full((tab.shape[0] - img.shape[0], img.shape[1], 3), 128, np.uint8)])
    img = np.hstack([img, tab[:img.shape[0]]])
    cv2.imwrite(str(out) + '_marks.png', img)
    json.dump({'how': how, 'checks': loo, 'map_to_shop': {'R': R.tolist(), 't': t.tolist()}, 'marks': rows}, open(str(out) + '_marks.json', 'w'), indent=1, default=float)
    print('picture', str(out) + '_marks.png')


if __name__ == '__main__':
    main()
