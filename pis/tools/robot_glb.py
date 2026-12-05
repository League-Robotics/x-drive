#!/usr/bin/env python3
"""Export the robot mock-up (design/assembly/frame.scad, plus the lidar pavilion and the tag hat)
as one small GLB for the 3D map on Golem's page: pis/golem_web/www/shop3d/robot.glb.

    uv run -q --with trimesh --with numpy --with scipy --with fast-simplification pis/tools/robot_glb.py

Needs OpenSCAD (/Applications/OpenSCAD.app) and design/viewer/stl_base/ (the printed parts as
mounted; made by `bash design/viewer/build.sh`, which this script does not run).

Each piece is exported from OpenSCAD as frame.scad places it (mm; x to the robot's RIGHT, y
FORWARD, z up from the underside of the rails), decimated, and turned into the robot base frame:
x forward, y left, z up, metres, origin at the centre of rotation (the chassis centre) on the
floor. The floor is the bottom of the wheels (20.5 mm under the rails in the mock-up, from
Eric's 23 mm floor to the bottom bent plate). So robot = (cad_y, -cad_x, cad_z + floor) / 1000.

The lidar pavilion (parts/lidar_mount, v5 legs and feet, v4 base) and the tag hat
(parts/tag_hat) are not in frame.scad: they sit centred on the top plate's middle LEGO plate
(base plate on the LEGO plate's top face), the lidar's cable toward the back (a guess; the
pavilion is the same all four ways round). The tag hat is its own node, `tag_hat`, so the page
can put the tag 62 picture on its top face.

The forward camera is not in the CAD; the page draws it.
Pieces are grouped by colour into a few meshes (one node per material), no normals (the page
shades them flat). Stand-ins in the CAD (motors, wheels, converter, battery holder) are stand-ins
here too: the wheels are 89 x 38 cylinders with the axle along the 45 degree wheel arm.
"""
import argparse, concurrent.futures as cf, subprocess, sys, tempfile
from pathlib import Path

import numpy as np, trimesh

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
DESIGN = REPO / 'design'
OUT = HERE.parent / 'golem_web' / 'www' / 'shop3d' / 'robot.glb'
WORK = HERE.parent / 'scratch' / 'robot_glb'
OSCAD = '/Applications/OpenSCAD.app/Contents/MacOS/OpenSCAD'

C = ['fl', 'fr', 'bl', 'br']
# material: colour (sRGB), pieces of frame.scad, faces to keep per piece (after decimation)
GROUPS = {
    'aluminium': ('#b9c0cc', ['rail_left', 'rail_right', 'flat_front', 'flat_front_bottom', 'flat_back', 'flat_mid',
                              'top_plate', 'shelf'] + [f'bent{s}_{c}' for s in 'TB' for c in C], 2500),
    'tetrix':    ('#9aa1ad', [f'vertical_{c}' for c in C], 3000),
    'printed':   ('#62c25a', [f'socket_{c}' for c in C] + [f'top_{c}' for c in C] + [f'shelfbr_{c}' for c in C]
                  + ['adapt_fl', 'adapt_fr', 'adapt_ml', 'adapt_mr', 'switch_frame', 'otos_mount'], 600),
    'lego':      ('#d6d9de', ['lego_left', 'lego_right', 'tlego_front', 'tlego_centre', 'tlego_back',
                              'tlego_left', 'tlego_right'], 'box'),   # holes decimate badly: plain slabs
    'wheel':     ('#e5b454', [f'wheel_{c}' for c in C], None),
    'motor':     ('#7d838e', [f'motor_{c}' for c in C], None),
    'hub':       ('#2a2d33', ['hub', 'hub_usb', 'switch', 'otos_board'], 'hull'),   # REV's mesh does not decimate
    'converter': ('#a7adb7', ['converter'], None),
    'battery':   ('#1f7f86', ['makita'], None),
}
# lidar pavilion and tag hat: wrapper scad snippets, in the pavilion's own frame (origin at the
# base plate's bottom centre)
LIDAR = {
    'pavilion_base': ('#3fae4a', 'base_plate();', 1500),
    'pavilion':      ('#e3a33a', 'for (a = corners) rotate(a - 45) { foot(); rotate(45) leg(); } deck();', 2000),
    'lidar':         ('#202227', 'lidar();', None),
    'tag_hat':       ('#ffffff', 'tag_hat();', None),
}


def srgb_to_linear(hexcol):
    c = np.array([int(hexcol[i:i + 2], 16) / 255 for i in (1, 3, 5)])
    return np.where(c <= 0.04045, c / 12.92, ((c + 0.055) / 1.055) ** 2.4)


def openscad(out, scad, *defs):
    r = subprocess.run([OSCAD, '--backend=manifold', *defs, '--export-format', 'binstl', '-o', str(out), str(scad)],
                       capture_output=True, text=True)
    if r.returncode or not out.exists():
        sys.exit(f'OpenSCAD failed on {out.name}:\n{r.stderr}')
    return out


def decimate(m, faces):
    if faces == 'box':
        return m.bounding_box.to_mesh()
    if faces == 'hull':
        return m.convex_hull if len(m.faces) > 1000 else m
    if faces and len(m.faces) > faces:
        try:
            m = m.simplify_quadric_decimation(face_count=faces)
        except Exception as e:   # leave it whole rather than fail
            print('  decimation failed:', e)
    return m


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('-o', '--out', default=str(OUT))
    ap.add_argument('--reuse', action='store_true', help='reuse the STLs already in pis/scratch/robot_glb/')
    a = ap.parse_args()
    if not (DESIGN / 'viewer' / 'stl_base' / 'channel_288.stl').exists():
        sys.exit('design/viewer/stl_base/ is missing: run `bash design/viewer/build.sh` first')
    WORK.mkdir(parents=True, exist_ok=True)

    jobs = {}
    frame = DESIGN / 'assembly' / 'frame.scad'
    for _, pieces, _ in GROUPS.values():
        for p in pieces:
            jobs[p] = (frame, '-D', f'piece="{p}"')
    wrap = WORK / 'pavilion_pieces.scad'
    wrap.write_text(f'include <{DESIGN}/parts/tag_hat/tag_hat.scad>\nhat = "none";\nwhich = "";\n'
                    + ''.join(f'if (which == "{k}") {{ {v[1]} }}\n' for k, v in LIDAR.items()))
    for k in LIDAR:
        jobs[k] = (wrap, '-D', f'which="{k}"')
    with cf.ThreadPoolExecutor(8) as ex:
        futs = {k: ex.submit(lambda k=k, v=v: (WORK / f'{k}.stl') if a.reuse and (WORK / f'{k}.stl').exists()
                             else openscad(WORK / f'{k}.stl', v[0], *v[1:])) for k, v in jobs.items()}
        stl = {k: f.result() for k, f in futs.items()}
    load = lambda k: trimesh.load_mesh(stl[k])

    # floor: the bottom of the wheels; pavilion: on the middle top LEGO plate
    floor = -min(load(f'wheel_{c}').bounds[0][2] for c in C)
    z_lego = load('tlego_centre').bounds[1][2]
    print(f'floor {floor:.1f} mm under the rails; pavilion base on the top LEGO plate at {z_lego:.1f} mm (CAD)')
    to_robot = np.array([[0, 1, 0, 0], [-1, 0, 0, 0], [0, 0, 1, floor], [0, 0, 0, 1]], float)
    to_robot[:3] /= 1000.0

    scene = trimesh.Scene()
    info = {}
    def add(name, col, meshes):
        m = trimesh.util.concatenate(meshes)
        m.apply_transform(to_robot)
        m.visual = trimesh.visual.TextureVisuals(material=trimesh.visual.material.PBRMaterial(
            name=name, baseColorFactor=list(srgb_to_linear(col)) + [1.0], metallicFactor=0.0, roughnessFactor=0.85))
        scene.add_geometry(m, node_name=name, geom_name=name)
        info[name] = (len(m.faces), m.bounds)
    for name, (col, pieces, faces) in GROUPS.items():
        add(name, col, [decimate(load(p), faces) for p in pieces])
    lift = trimesh.transformations.translation_matrix([0, 0, z_lego])
    for name, (col, _, faces) in LIDAR.items():
        add(name, col, [decimate(load(name), faces).apply_transform(lift)])

    out = Path(a.out)
    out.write_bytes(trimesh.exchange.gltf.export_glb(scene, include_normals=False))
    for k, (n, b) in info.items():
        print(f'  {k:14s} {n:6d} faces  x {b[0][0]:+.3f}..{b[1][0]:+.3f}  y {b[0][1]:+.3f}..{b[1][1]:+.3f}  z {b[0][2]:.3f}..{b[1][2]:.3f} m')
    print(f'{sum(n for n, _ in info.values())} faces, {out.stat().st_size / 1e6:.2f} MB -> {out}')


if __name__ == '__main__':
    main()
