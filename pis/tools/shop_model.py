#!/usr/bin/env python3
"""The shop as boxes 36 in. high, in the robot's shop frame, from Eric's marked-up site map.

    uv run -q --with numpy --with opencv-python-headless --with trimesh pis/tools/shop_model.py \\
        --overlay ~/Downloads/UpdatedMap/"Canvas 1.svg" [--out pis/slam/shop_model]

Sources (Eric's, golden):
  - The garage drawing (slam/garage_existing.json, placed by scratch/garage/garage_overlay.json):
    its walls, cut where a door goes to the floor, and the pieces Eric confirmed on 2026-12-03
    (the orange outlines of slam/site_map.png).
  - The cyan rectangles Eric drew in OmniGraffle over slam/site_map_quarter_inch.png (1/4 in. = 1 ft,
    the PNG placed at its stored size, 18 pt per foot): benches, cabinets and other obstacles.
Everything (walls too) is a box from the floor to HEIGHT (36 in., Eric 2026-12-03).

Writes OUT/:
  model.json      every box: name, source, its four corners in the shop frame (m), height
  shop_map.pgm/.yaml  occupancy map for ROS map_server / nav2 / slam_toolbox, 2.5 cm cells, in the
                  shop frame (x north, y west): black = box or wall, white = floor inside the garage and
                  the mapped yard, grey = unknown
  keepout.npz     'boxes' on the navigator's 1 cm grid (golem_web/gridmap.py extent, rows = y, cols = x)
  plan.png        the boxes over the to-scale site map, labelled, to check against it
  shop36.glb      the boxes as a plain 3D model (walls light, cyan and orange boxes in their colours)
"""
import argparse, json, math, re, sys
from pathlib import Path

import cv2, numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import garage_overlay as GO                                    # noqa: E402
sys.path.insert(0, str(HERE.parent / 'golem_web'))
import gridmap as GM                                           # noqa: E402

IN = 0.0254
HEIGHT = 36 * IN


def svg_rects(path):
    """The cyan rectangles (fill #40ffff) of an OmniGraffle SVG export, and the placed map image."""
    s = Path(path).read_text()
    img = re.search(r'<image[^>]*width="([\d.]+)"[^>]*height="([\d.]+)"[^>]*translate\(([-\d.]+) ([-\d.]+)\)', s)
    iw, ih, ox, oy = (float(v) for v in img.groups())
    rects = []
    for m in re.finditer(r'<g id="(Graphic_\d+)">\s*<rect x="([-\d.]+)" y="([-\d.]+)" width="([\d.]+)" height="([\d.]+)" fill="#40ffff"', s):
        rects.append((m.group(1), *(float(v) for v in m.groups()[1:])))
    return (iw, ih, ox, oy), rects


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--overlay', required=True, help="Eric's SVG with the cyan rectangles")
    ap.add_argument('--map-json', default=str(HERE.parent / 'slam' / 'site_map_quarter_inch.json'))
    ap.add_argument('--out', default=str(HERE.parent / 'slam' / 'shop_model'))
    ap.add_argument('--viewer', action='store_true', help='also build viewer/shop.html (design/viewer: garage 3D Viewer Reference)')
    ap.add_argument('--tex', default='', help='with --viewer: a cabinet_photos.py OUT dir; its tex/ photos go on the box faces')
    a = ap.parse_args()
    out = Path(a.out); out.mkdir(parents=True, exist_ok=True)

    # ── the to-scale map's geometry (tools/site_map.py --scale-in-per-ft 0.25) ──
    mj = json.load(open(a.map_json))
    Wpx, Hpx = mj['size_px']
    PX = mj['px_per_ft'] / 0.3048                             # px per m
    x0, y0 = mj['top_left_shop_m']
    band = Hpx - int((8.0 - x0) * PX)                          # header band above the map (site_map: x1 = 8.0)
    (iw, ih, ox, oy), rects = svg_rects(a.overlay)
    pt_per_px = iw / Wpx
    assert abs(ih / Hpx - pt_per_px) < 1e-6, 'image not placed at a uniform scale'
    def svg_to_shop(X, Y):
        col, row = (X - ox) / pt_per_px, (Y - oy) / pt_per_px
        return (x0 + (row - band) / PX, y0 + col / PX)         # (shop x, shop y)

    boxes = []
    for gid, X, Y, w, h in rects:
        c = [svg_to_shop(X, Y), svg_to_shop(X + w, Y), svg_to_shop(X + w, Y + h), svg_to_shop(X, Y + h)]
        boxes.append({'name': 'cyan ' + gid.split('_')[1], 'source': 'Eric overlay 2026-12-03 (cyan)', 'kind': 'cyan',
                      'corners': [[round(p, 4) for p in q] for q in c], 'height': HEIGHT})

    g = json.load(open(HERE.parent / 'scratch' / 'garage' / 'garage_overlay.json'))
    ga, gb = g['sw_corner_shop']; gth = math.radians(g['turn_deg'])
    S = lambda pts: GO.to_shop(pts, ga, gb, gth)
    G = GO.G
    for k in G['confirmed_by_eric_2026_12_03']:
        X0, X1, Y0, Y1 = G['items'][k]
        c = S([(X0, Y0), (X1, Y0), (X1, Y1), (X0, Y1)])
        boxes.append({'name': k, 'source': 'garage drawing, confirmed by Eric 2026-12-03 (orange)', 'kind': 'orange',
                      'corners': np.round(c, 4).tolist(), 'height': HEIGHT})

    # walls: each side a run of boxes, cut at the openings that reach the floor (doors)
    Wd, L, T = G['W'], G['L'], G['T']
    def wall_runs(side):
        if side in ('south', 'north'):
            lo, hi = 0.0, Wd
        else:
            lo, hi = 0.0, L
        cuts = sorted((s0, s1) for s0, s1, sill, head in G['openings'].get(side, []) if sill <= 0)
        runs, at = [], lo
        for s0, s1 in cuts:
            if s0 > at:
                runs.append((at, s0))
            at = max(at, s1)
        if at < hi:
            runs.append((at, hi))
        return runs
    for side in ('south', 'north', 'west', 'east'):
        for s0, s1 in wall_runs(side):
            if side == 'south':
                q = [(s0, 0), (s1, 0), (s1, T['south']), (s0, T['south'])]
            elif side == 'north':
                q = [(s0, L - T['north']), (s1, L - T['north']), (s1, L), (s0, L)]
            elif side == 'west':
                q = [(0, s0), (T['west'], s0), (T['west'], s1), (0, s1)]
            else:
                q = [(Wd - T['east'], s0), (Wd, s0), (Wd, s1), (Wd - T['east'], s1)]
            boxes.append({'name': 'wall %s %.0f-%.0f in' % (side, s0, s1), 'source': 'garage drawing (walls, doors open)',
                          'kind': 'wall', 'corners': np.round(S(q), 4).tolist(), 'height': HEIGHT})
    inside = S([(0, 0), (Wd, 0), (Wd, L), (0, L)])

    json.dump({'frame': 'shop: x north, y west, m; z up from the floor', 'height_m': HEIGHT,
               'garage_outline': np.round(inside, 4).tolist(), 'boxes': boxes}, open(out / 'model.json', 'w'), indent=1)

    # ── occupancy map for ROS (map_server convention: row 0 = top = largest map y; cols = x) ──
    RES = 0.025
    mx0, mx1, my0, my1 = GM.X0, GM.X1, GM.Y0, GM.Y1
    nx, ny = int(round((mx1 - mx0) / RES)), int(round((my1 - my0) / RES))
    occ = np.full((ny, nx), 205, np.uint8)                     # unknown
    def poly_rc(c, res, X0_, Y0_, rows_up):
        c = np.asarray(c)
        cols = (c[:, 0] - X0_) / res
        rows = (c[:, 1] - Y0_) / res
        return np.c_[cols, rows].round().astype(np.int32)
    # free: the garage's inside and where the yard SLAM map / lidar saw floor (the to-scale map's light pixels)
    ytop = lambda P: np.c_[P[:, 0], (ny - P[:, 1])]            # flip rows so y grows upward in the picture
    cv2.fillPoly(occ, [ytop(poly_rc(inside, RES, mx0, my0, True))], 254)
    sm = cv2.imread(str(HERE.parent / 'slam' / 'site_map_quarter_inch.png'), cv2.IMREAD_GRAYSCALE)
    if sm is not None:
        rr, cc = np.mgrid[0:ny, 0:nx]
        sx, sy = mx0 + (cc + 0.5) * RES, my0 + (ny - 1 - rr + 0.5) * RES
        pr = (band + (sx - x0) * PX).astype(int); pc = ((sy - y0) * PX).astype(int)
        ok = (pr >= band) & (pr < Hpx) & (pc >= 0) & (pc < Wpx)
        light = np.zeros_like(ok)
        light[ok] = sm[pr[ok], pc[ok]] > 225
        occ[light & (occ == 205)] = 254
    for b in boxes:
        cv2.fillPoly(occ, [ytop(poly_rc(b['corners'], RES, mx0, my0, True))], 0)
    cv2.imwrite(str(out / 'shop_map.pgm'), occ)
    (out / 'shop_map.yaml').write_text(
        'image: shop_map.pgm\nmode: trinary\nresolution: %g\norigin: [%g, %g, 0.0]\nnegate: 0\n'
        'occupied_thresh: 0.65\nfree_thresh: 0.25\n# frame: the robot\'s shop frame (x north, y west), not a SLAM map frame\n'
        % (RES, mx0, my0))

    # ── keep-out on the navigator's grid (1 cm, rows = y from Y0, cols = x from X0) ──
    k = np.zeros((int(round((my1 - my0) / GM.RES2)), int(round((mx1 - mx0) / GM.RES2))), np.uint8)
    for b in boxes:
        cv2.fillPoly(k, [poly_rc(b['corners'], GM.RES2, mx0, my0, False)], 1)
    np.savez_compressed(out / 'keepout.npz', boxes=k.astype(bool), x0=mx0, y0=my0, res=GM.RES2)

    # ── check picture on the to-scale map ──
    big = cv2.imread(str(HERE.parent / 'slam' / 'site_map_quarter_inch.png'))
    if big is not None:
        def topx(p):
            return (int(round((p[1] - y0) * PX)), int(round(band + (p[0] - x0) * PX)))
        colr = {'cyan': (200, 140, 0), 'orange': (0, 120, 255), 'wall': (40, 40, 40)}
        ov = big.copy()
        for b in boxes:
            q = np.array([topx(p) for p in b['corners']], np.int32)
            cv2.fillPoly(ov, [q], colr[b['kind']])
        big = cv2.addWeighted(ov, 0.45, big, 0.55, 0)
        for b in boxes:
            if b['kind'] == 'wall':
                continue
            q = np.array([topx(p) for p in b['corners']], np.int32)
            cv2.polylines(big, [q], True, colr[b['kind']], 5)
            c = q.mean(0).astype(int)
            cv2.putText(big, b['name'].replace('cyan ', 'c'), (c[0] - 40, c[1] + 12), cv2.FONT_HERSHEY_SIMPLEX, 1.6, (0, 0, 0), 4, cv2.LINE_AA)
        cv2.imwrite(str(out / 'plan.png'), cv2.resize(big, (big.shape[1] // 3, big.shape[0] // 3), interpolation=cv2.INTER_AREA))

    # ── plain 3D model ──
    try:
        import trimesh
        parts = []
        rgba = {'cyan': [64, 220, 230, 255], 'orange': [255, 150, 40, 255], 'wall': [215, 210, 200, 255]}
        for b in boxes:
            m = prism(b['corners'], b['height'])
            m.visual.face_colors = rgba[b['kind']]
            parts.append(m)
        fl = prism(inside, 0.005); fl.apply_translation([0, 0, -0.005]); fl.visual.face_colors = [120, 120, 125, 255]
        parts.append(fl)
        scene = trimesh.Scene()
        for i, m in enumerate(parts):
            scene.add_geometry(to_gltf_axes(m), node_name='part%d' % i)
        scene.export(out / 'shop36.glb')
    except ImportError as e:
        print('no GLB:', e)
    if a.viewer:
        viewer_page(boxes, inside, a.tex)
    n = {kk: sum(b['kind'] == kk for b in boxes) for kk in ('cyan', 'orange', 'wall')}
    print('boxes', n, '->', out)


def to_view(p):
    """Shop m (x north, y west) -> viewer mm (x west, y south, z up): seen from above, south is up
    and west is right, as on Eric's maps."""
    return np.c_[np.asarray(p)[:, 1] * 1000, -np.asarray(p)[:, 0] * 1000]


def write_stl(path, corners, z0, z1):
    """Binary STL of an upright prism over a 4-corner footprint (viewer mm)."""
    import struct
    c = np.asarray(corners, float)
    d1, d2 = c[1] - c[0], c[2] - c[1]
    if d1[0] * d2[1] - d1[1] * d2[0] < 0:
        c = c[::-1]
    v = np.r_[np.c_[c, np.full(4, z0)], np.c_[c, np.full(4, z1)]]
    f = [[0, 2, 1], [0, 3, 2], [4, 5, 6], [4, 6, 7]]
    for i in range(4):
        j = (i + 1) % 4
        f += [[i, j, 4 + j], [i, 4 + j, 4 + i]]
    with open(path, 'wb') as fo:
        fo.write(b'shop box'.ljust(80, b' ') + struct.pack('<I', len(f)))
        for t in f:
            a, b, cc = v[t[0]], v[t[1]], v[t[2]]
            nrm = np.cross(b - a, cc - a); nrm = nrm / (np.linalg.norm(nrm) or 1)
            fo.write(struct.pack('<12fH', *nrm, *a, *b, *cc, 0))


def ft_in(m):
    inch = round(m / IN)
    return "%d' %d\"" % (inch // 12, inch % 12)


def viewer_page(boxes, inside, tex_dir=''):
    """STLs and page settings for design/viewer, then pack.py -> viewer/shop.html."""
    import subprocess
    vd = HERE.parent.parent / 'design' / 'viewer'
    sd = vd / 'stl_shop'
    if sd.exists():
        for f in sd.glob('*.stl'):
            f.unlink()
    sd.mkdir(exist_ok=True)
    write_stl(sd / 'floor.stl', to_view(inside), -20, 0)
    groups = {'wall': [], 'cyan': [], 'orange': []}
    # photo textures (tools/cabinet_photos.py): one photo per face, a quad 3 mm out from the face
    tex = {}
    ntex = 0
    if tex_dir and (Path(tex_dir) / 'tex' / 'faces.json').exists():
        import shutil
        td = HERE.parent.parent / 'viewer' / 'shop_tex'
        if td.exists():
            shutil.rmtree(td)
        td.mkdir()
        for f in json.load(open(Path(tex_dir) / 'tex' / 'faces.json')):
            src = Path(tex_dir) / 'tex' / f['img']
            shutil.copy(src, td / f['img'])
            c = np.array(f['corners'], float)                    # shop m: bottom left, bottom right, top right, top left
            ctr = np.mean(boxes[f['box']]['corners'], 0)
            mid = c[:2, :2].mean(0)
            n = mid - ctr
            e = c[1, :2] - c[0, :2]
            nn = np.array([e[1], -e[0]]) / (np.linalg.norm(e) or 1)
            if np.dot(nn, n) < 0:
                nn = -nn
            c[:, :2] += nn * 0.003
            v = np.c_[to_view(c[:, :2]), c[:, 2] * 1000]
            fr = to_view(np.array([f['pose'][:2]]))[0]                  # where the robot stood for the photo
            tex.setdefault(f['box'], []).append({'img': f['img'], 'c': np.round(v, 1).tolist(), 'from': [round(float(fr[0]), 1), round(float(fr[1]), 1), 1100.0]})
            ntex += 1
    for i, b in enumerate(boxes):
        sid = 'box%02d' % i
        c = to_view(b['corners'])
        write_stl(sd / (sid + '.stl'), c, 0, b['height'] * 1000)
        sides = [math.dist(b['corners'][0], b['corners'][1]), math.dist(b['corners'][1], b['corners'][2])]
        col = {'wall': '#cfc8bb', 'cyan': '#3fc9d6', 'orange': '#f0973a'}[b['kind']]
        label = b['name'].replace('cyan ', 'c') if b['kind'] != 'wall' else b['name'].replace('wall ', '').replace(' in', ' in.')
        groups[b['kind']].append({'id': sid, 'label': label, 'move': 0,
                                  'note': '%s x %s, 36 in. high. %s' % (ft_in(sides[0]), ft_in(sides[1]), b['source']),
                                  'meshes': [[sid, col]], **({'tex': tex[i]} if i in tex else {})})
    page = {
        'variant': 'shop', 'title': 'Shop model, 36 in. high',
        'sub': "The garage and the work patio as boxes 36 in. high: the garage walls (doors open), the "
               "pieces Eric confirmed in the garage drawing (orange) and the benches and obstacles he marked on "
               "the to-scale site map (cyan), 2026-12-03. " + (
                   "%d faces carry a photo from the robot's colour camera, one photo per face (no stitching), "
                   "taken square or at an angle and straightened onto the face; black = outside that photo." % ntex
                   if ntex else "Not textured yet."),
        'tex_dir': 'shop_tex/',
        'mesh_q': 0.5, 'grid': 304.8, 'far': 200000, 'near': 10, 'mark': 40,
        'groups': [
            {'name': 'Floor', 'items': [{'id': 'floor', 'label': 'Garage floor', 'note': 'inside the outer walls', 'move': 0,
                                         'meshes': [['floor', '#8d9196']]}]},
            {'name': 'Benches and obstacles (cyan, Eric)', 'items': groups['cyan']},
            {'name': 'Garage drawing pieces (orange, confirmed)', 'items': groups['orange']},
            {'name': 'Garage walls (36 in. cut)', 'items': groups['wall']},
        ],
        'axes': '<b>x</b> west, <b>y</b> south, <b>z</b> up, mm, from the shop origin (under buzzkill camera 7). '
                'Top view: south up, west right, as Eric\'s maps. Grid 1 ft.',
        'status': 'Built by pis/tools/shop_model.py --viewer from pis/slam/shop_model/model.json.',
    }
    (vd / 'shop.json').write_text(json.dumps(page, indent=1))
    r = subprocess.run(['/opt/homebrew/bin/uv', 'run', '-q', '--with', 'numpy', 'python', 'pack.py', 'stl_shop',
                        'template.html', '../../viewer/shop.html', 'shop.json'], cwd=vd, capture_output=True, text=True)
    print(r.stdout.strip() or r.stderr[-400:])


def prism(corners, h):
    """A box standing on the floor over a 4-corner footprint (shop m), z up."""
    import trimesh
    c = np.asarray(corners, float)
    d1, d2 = c[1] - c[0], c[2] - c[1]
    if d1[0] * d2[1] - d1[1] * d2[0] < 0:                    # counter-clockwise from above
        c = c[::-1]
    v = np.r_[np.c_[c, np.zeros(4)], np.c_[c, np.full(4, h)]]
    f = [[0, 2, 1], [0, 3, 2], [4, 5, 6], [4, 6, 7]]
    for i in range(4):
        j = (i + 1) % 4
        f += [[i, j, 4 + j], [i, 4 + j, 4 + i]]
    return trimesh.Trimesh(v, f, process=False)


def to_gltf_axes(m):
    """Shop frame (x north, y west, z up) -> glTF (y up): X = -y (east), Y = z, Z = -x (south)."""
    m = m.copy()
    v = m.vertices.copy()
    m.vertices = np.c_[-v[:, 1], v[:, 2], -v[:, 0]]
    return m


if __name__ == '__main__':
    main()
