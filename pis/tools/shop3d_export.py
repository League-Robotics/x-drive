#!/usr/bin/env python3
"""Export the shop box model and its photo textures for the 3D map on Golem's page
(pis/golem_web/www/shop3d/, deployed with the golem_web role).

    uv run -q --with numpy --with opencv-contrib-python-headless pis/tools/shop3d_export.py [--tex pis/scratch/cab1203 pis/scratch/yard_20261204/cab ...]

Writes shop3d/model.json (shop frame: x north, y west, z up, m): the garage outline, the boxes
(corners, height, kind, name) and the textured faces (image, four corners bottom left, bottom
right, top right, top left, set 3 mm out from the box so they do not fight its sides), Eric's taped
marks and the two zero lines (tools/datums_map.py, the golden datums); the face images
(cabinet_photos.py texture, shrunk to at most 900 px wide); and tag62.png, the robot's
AprilTag (36h11 #62) for the avatar's hat.
"""
import argparse, json, shutil
from pathlib import Path

import cv2, numpy as np

HERE = Path(__file__).resolve().parent
OUT = HERE.parent / 'golem_web' / 'www' / 'shop3d'


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--tex', nargs='+', default=[str(HERE.parent / 'scratch' / 'cab1203'), str(HERE.parent / 'scratch' / 'yard_20261204' / 'cab')],
                    help='cabinet_photos.py OUT dirs (inside, and the yard: --yard, 2026-12-04)')
    a = ap.parse_args()
    m = json.load(open(HERE.parent / 'slam' / 'shop_model' / 'model.json'))
    keep = (OUT / 'robot.glb').read_bytes() if (OUT / 'robot.glb').exists() else None   # robot_glb.py's, not ours
    if OUT.exists():
        shutil.rmtree(OUT)
    OUT.mkdir(parents=True)
    if keep:
        (OUT / 'robot.glb').write_bytes(keep)
    faces = []
    texs = [(Path(t), f) for t in a.tex if (Path(t) / 'tex' / 'faces.json').exists()
            for f in json.load(open(Path(t) / 'tex' / 'faces.json'))]
    for tdir, f in texs:
        img = cv2.imread(str(tdir / 'tex' / f['img']))
        if img is None:
            continue
        if img.shape[1] > 900:
            img = cv2.resize(img, (900, round(img.shape[0] * 900 / img.shape[1])), interpolation=cv2.INTER_AREA)
        cv2.imwrite(str(OUT / f['img']), img, [cv2.IMWRITE_JPEG_QUALITY, 82])
        c = np.array(f['corners'], float)
        ctr = np.mean(m['boxes'][f['box']]['corners'], 0)
        e = c[1, :2] - c[0, :2]
        nn = np.array([e[1], -e[0]]) / (np.linalg.norm(e) or 1)
        if np.dot(nn, c[:2, :2].mean(0) - ctr) < 0:
            nn = -nn
        c[:, :2] += nn * 0.003
        faces.append({'id': f['id'], 'box': f['box'], 'img': f['img'], 'c': np.round(c, 4).tolist()})
    import importlib.util
    spec = importlib.util.spec_from_file_location('datums_map', HERE / 'datums_map.py')
    dm = importlib.util.module_from_spec(spec); spec.loader.exec_module(dm)
    marks = [{'label': l.replace(' (origin)', ''), 'x': x, 'y': y, 'kind': k, 'facing': f} for l, x, y, k, f in dm.MARKS]
    lines = [{'label': 'east-west zero (chalk line)', 'a': [-4.3, dm.EW0], 'b': [dm.NS0 + 0.3, dm.EW0]},
             {'label': 'north-south zero (yard door threshold)', 'a': [dm.NS0, -3.6], 'b': [dm.NS0, 11.0]}]
    model = {'frame': m['frame'], 'outline': m['garage_outline'], 'marks': marks, 'lines': lines,
             'boxes': [{'name': b['name'], 'kind': b['kind'], 'corners': b['corners'], 'height': b['height']} for b in m['boxes']],
             'faces': faces}
    (OUT / 'model.json').write_text(json.dumps(model))
    # The robot's tag, 36h11 #62, with a white border, for the hat on the avatar.
    d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
    tag = cv2.aruco.generateImageMarker(d, 62, 160) if hasattr(cv2.aruco, 'generateImageMarker') else cv2.aruco.drawMarker(d, 62, 160)
    cv2.imwrite(str(OUT / 'tag62.png'), cv2.copyMakeBorder(tag, 24, 24, 24, 24, cv2.BORDER_CONSTANT, value=255))
    print(len(model['boxes']), 'boxes,', len(faces), 'textured faces ->', OUT)


if __name__ == '__main__':
    main()
