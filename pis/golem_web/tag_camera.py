#!/usr/bin/env python3
"""AprilTags seen by heimdall's USB camera, read straight from the camera (no AprilCam).

Runs on heimdall as golem-tags.service (role golem_web, golem_web_tags). Every frame (about 5 a
second at 1920x1080) it looks for the tag families given (default: 25h9, the datum marks, and
36h11, the robot's own tag and the floor tags) and writes, in --out-dir:

  tags.json   the latest frame's tags: family, id, centre and corners in pixels, side in pixels;
              'lines': white lines on the floor (floor_lines.py), ends in pixels, angle against
              straight up the picture; and 'seen', the last sighting of every tag in the past minute
  frame.jpg   the frame (960 wide) with the tags outlined, twice a second
  full.jpg    the raw frame at full size, every --full-every seconds (for calibration)
  focus.jpg   with --focus: the middle of the picture at full size (1 camera pixel = 1 jpeg
              pixel), with tags.json's 'sharpness' (variance of the Laplacian there; higher is
              sharper, only comparable for the same scene and light): for focusing a lens by hand

nginx on heimdall serves that directory at http://golem.home/tags/. With --cal (the floor camera's
calibration, pis/slam/floorcam_cal.json, from pis/tools/floor_cam_cal.py) every tag and line also
gets 'floor_m': where it is on the floor in metres, [ahead, left] of the robot's centre of
rotation; lines also 'floor_angle_deg' (0 = fore and aft) and 'offset_m' (how far the line passes
to the left of the centre of rotation). With --intrinsics (a lens model, AprilCam's
intrinsics.json format: camera_matrix, dist_coeffs, image_size) every tag gets 'ray': its
direction from the camera as [x, y] on the plane one unit along the optical axis, lens
distortion removed (for the ceiling camera: multiply by the height to the ceiling for metres).

    python3 tag_camera.py --device /dev/v4l/by-id/usb-...-video-index0 --size 1920x1080
"""
import argparse
import json
import math
import os
import subprocess
import time

import cv2
import cv2.aruco as A

import floor_lines

FAMILIES = {'16h5': A.DICT_APRILTAG_16h5, '25h9': A.DICT_APRILTAG_25h9,
            '36h10': A.DICT_APRILTAG_36h10, '36h11': A.DICT_APRILTAG_36h11}


def write_atomic(path, data):
    tmp = path + '.tmp'
    with open(tmp, 'wb') as f:
        f.write(data)
    os.replace(tmp, path)


class Floor:
    """Picture pixels to the floor, in metres ahead of and left of the robot's centre of rotation."""

    def __init__(self, path, w, h):
        import numpy as np
        c = json.load(open(path))
        sx, sy = w / c.get('image_size', [1920, 1080])[0], h / c.get('image_size', [1920, 1080])[1]
        K = np.array(c['K'], float)
        K[0] *= sx; K[1] *= sy
        self.np, self.K, self.dist = np, K, np.array(c['dist'], float)
        self.n, self.d = np.array(c['floor_normal_cam']), c['floor_dist_m']
        self.o, self.f, self.l = (np.array(c[k]) for k in ('robot_origin_cam', 'robot_fwd_cam', 'robot_left_cam'))

    def to_pixel(self, floor_pts):
        """[ahead, left] m on the floor -> picture pixels (for drawing)."""
        np = self.np
        q = np.array([self.o + a * self.f + l * self.l for a, l in floor_pts], float)
        px, _ = cv2.projectPoints(q, np.zeros(3), np.zeros(3), self.K, self.dist)
        return px.reshape(-1, 2)

    def __call__(self, pts):
        np = self.np
        p = cv2.undistortPoints(np.asarray(pts, np.float64).reshape(-1, 1, 2), self.K, self.dist).reshape(-1, 2)
        ray = np.c_[p, np.ones(len(p))]
        q = ray * (self.d / (ray @ self.n))[:, None] - self.o
        return np.c_[q @ self.f, q @ self.l]


def open_camera(dev, w, h, v4l2, fps=0):
    if v4l2:
        # Camera controls (exposure and so on) as v4l2-ctl takes them: "auto_exposure=1,exposure_time_absolute=80".
        subprocess.run(['v4l2-ctl', '-d', dev, '--set-ctrl', v4l2], check=False)
    c = cv2.VideoCapture(dev, cv2.CAP_V4L2)
    c.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
    c.set(cv2.CAP_PROP_FRAME_WIDTH, w)
    c.set(cv2.CAP_PROP_FRAME_HEIGHT, h)
    c.set(cv2.CAP_PROP_BUFFERSIZE, 1)
    if fps:
        c.set(cv2.CAP_PROP_FPS, fps)      # a camera keeps the last rate set, by anyone
    return c


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--device', required=True)
    ap.add_argument('--size', default='1920x1080')
    ap.add_argument('--families', default='25h9,36h11', help='any of ' + ','.join(FAMILIES) + ' ("" = look for no tags)')
    ap.add_argument('--out-dir', default='/run/golem_tags')
    ap.add_argument('--v4l2', default='', help='camera controls set at every open (v4l2-ctl --set-ctrl syntax)')
    ap.add_argument('--jpeg-every', type=float, default=0.5, help='s between annotated frames')
    ap.add_argument('--no-lines', dest='lines', action='store_false', help='do not look for white lines (a camera that does not see the floor)')
    ap.add_argument('--intrinsics', default='', help="lens model (AprilCam intrinsics.json): adds each tag's 'ray'")
    ap.add_argument('--cal', default='', help='floor camera calibration (JSON): adds floor positions')
    ap.add_argument('--full-every', type=float, default=2.0, help='s between full-size raw frames (0 = none)')
    ap.add_argument('--jpeg-width', type=int, default=960, help='width of frame.jpg')
    ap.add_argument('--fps', type=int, default=0, help='frame rate to ask the camera for (0 = leave it)')
    ap.add_argument('--focus', action='store_true', help="write focus.jpg and 'sharpness' (focusing the lens)")
    a = ap.parse_args()
    w, h = (int(v) for v in a.size.split('x'))
    os.makedirs(a.out_dir, exist_ok=True)
    params = A.DetectorParameters_create()
    params.cornerRefinementMethod = A.CORNER_REFINE_SUBPIX
    dicts = {f: A.getPredefinedDictionary(FAMILIES[f]) for f in a.families.split(',') if f}
    seen = {}                                  # 'family/id' -> last sighting
    floor = Floor(a.cal, w, h) if a.cal and os.path.exists(a.cal) else None
    lens = None
    if a.intrinsics and os.path.exists(a.intrinsics):
        import numpy as np
        li = json.load(open(a.intrinsics))
        lK = np.array(li['camera_matrix'], float)
        lK[0] *= w / li['image_size'][0]; lK[1] *= h / li['image_size'][1]
        lens = (np, lK, np.array(li['dist_coeffs'], float))
    cam, n, t_jpg, t_full, rate = None, 0, 0.0, 0.0, 0.0
    status = 'starting'
    while True:
        if cam is None:
            cam = open_camera(a.device, w, h, a.v4l2, a.fps)
            if not cam.isOpened():
                status, cam = 'camera would not open', None
                write_atomic(os.path.join(a.out_dir, 'tags.json'), json.dumps({'t': time.time(), 'status': status}).encode())
                time.sleep(2.0)
                continue
        t0 = time.time()
        ok, frame = cam.read()
        if not ok:
            status = 'camera gave no frame; reopening'
            cam.release()
            cam = None
            write_atomic(os.path.join(a.out_dir, 'tags.json'), json.dumps({'t': time.time(), 'status': status}).encode())
            time.sleep(1.0)
            continue
        t1 = time.time()
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        tags = []
        for fam, d in dicts.items():
            corners, ids, _ = A.detectMarkers(gray, d, parameters=params)
            if ids is None:
                continue
            for cc, i in zip(corners, ids.ravel()):
                p = cc.reshape(-1, 2)
                side = sum(math.dist(p[k], p[(k + 1) % 4]) for k in range(4)) / 4
                tags.append({'family': fam, 'id': int(i), 'centre': [round(float(v), 1) for v in p.mean(0)],
                             'corners': [[round(float(x), 1), round(float(y), 1)] for x, y in p], 'side_px': round(side, 1)})
        t_tags = time.time()
        try:
            lines = floor_lines.find_lines(gray, [tg['corners'] for tg in tags]) if a.lines else []
        except Exception as exc:                  # a bad frame must not stop the tags
            lines = [{'error': repr(exc)}]
        # The yard's white marks are painted crosses now (Eric, 2026-12-03: look for lines, not
        # spots); the round-dot finder took paint specks for marks and is no longer run.
        dots = []
        try:
            crosses = floor_lines.find_crosses(gray, floor, [tg['corners'] for tg in tags]) if (a.lines and floor is not None) else []
        except Exception as exc:
            crosses = [{'error': repr(exc)}]
        if lens is not None and tags:
            np_, lK, ld = lens
            rays = cv2.undistortPoints(np_.array([tg['centre'] for tg in tags], np_.float64).reshape(-1, 1, 2), lK, ld).reshape(-1, 2)
            for tg, r in zip(tags, rays):
                tg['ray'] = [round(float(r[0]), 5), round(float(r[1]), 5)]
        if floor is not None:
            for tg in tags:
                tg['floor_m'] = [round(float(v), 4) for v in floor([tg['centre']])[0]]
            for ln in lines:
                if 'p1' in ln:
                    e = floor([ln['p1'], ln['p2']])
                    ln['floor_m'] = [[round(float(v), 4) for v in e[0]], [round(float(v), 4) for v in e[1]]]
                    d = e[1] - e[0]
                    ln['floor_angle_deg'] = round(math.degrees(math.atan2(d[1], d[0])), 1)
                    L = math.hypot(*d)
                    # signed distance from the centre of rotation to the line, + = the line is to the left
                    ln['offset_m'] = round(float((e[0][1] * d[0] - e[0][0] * d[1]) / L), 4) if L > 0 else None
            for dt in dots:
                if 'centre' in dt:
                    dt['floor_m'] = [round(float(v), 4) for v in floor([dt['centre']])[0]]
                    dt['diam_m'] = round(float(abs(floor([[dt['centre'][0] - dt['diam_px'] / 2, dt['centre'][1]]])[0][1]
                                                    - floor([[dt['centre'][0] + dt['diam_px'] / 2, dt['centre'][1]]])[0][1])), 4)
        sharp, crop = None, None
        if a.focus:
            fh, fw = gray.shape
            cw, ch = min(fw, 960), min(fh, 720)
            y0, x0 = (fh - ch) // 2, (fw - cw) // 2
            crop = frame[y0:y0 + ch, x0:x0 + cw]
            sharp = round(float(cv2.Laplacian(gray[y0:y0 + ch, x0:x0 + cw], cv2.CV_64F).var()), 1)
        t2 = time.time()
        n += 1
        rate = 0.9 * rate + 0.1 / max(1e-3, t2 - getattr(main, 'last', t2 - 0.2))
        main.last = t2
        for tg in tags:
            seen['%s/%d' % (tg['family'], tg['id'])] = {'t': round(t2, 2), 'centre': tg['centre'], 'side_px': tg['side_px']}
        for k in [k for k, v in seen.items() if t2 - v['t'] > 60]:
            del seen[k]
        status = 'ok'
        write_atomic(os.path.join(a.out_dir, 'tags.json'), json.dumps({
            't': round(t2, 3), 'status': status, 'frame': n, 'size': [frame.shape[1], frame.shape[0]],
            'fps': round(rate, 1), 'grab_ms': round((t1 - t0) * 1000), 'detect_ms': round((t_tags - t1) * 1000),
            'lines_ms': round((t2 - t_tags) * 1000), 'families': list(dicts), 'tags': tags, 'lines': lines, 'dots': dots, 'crosses': crosses,
            'seen': seen, 'sharpness': sharp}).encode())
        if a.full_every and t2 - t_full > a.full_every:
            t_full = t2
            ok, jpg = cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, 95])
            if ok:
                write_atomic(os.path.join(a.out_dir, 'full.jpg'), jpg.tobytes())
        if t2 - t_jpg > a.jpeg_every:
            t_jpg = t2
            if crop is not None:
                fimg = crop.copy()
                cv2.putText(fimg, 'sharpness %.1f' % sharp, (12, 36), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 0, 0), 5)
                cv2.putText(fimg, 'sharpness %.1f' % sharp, (12, 36), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 255, 255), 2)
                ok, jpg = cv2.imencode('.jpg', fimg, [cv2.IMWRITE_JPEG_QUALITY, 90])
                if ok:
                    write_atomic(os.path.join(a.out_dir, 'focus.jpg'), jpg.tobytes())
            s = a.jpeg_width / frame.shape[1]
            img = frame.copy() if s == 1 else cv2.resize(frame, None, fx=s, fy=s, interpolation=cv2.INTER_AREA)
            for ln in lines:
                if 'p1' in ln:
                    cv2.line(img, (int(ln['p1'][0] * s), int(ln['p1'][1] * s)), (int(ln['p2'][0] * s), int(ln['p2'][1] * s)), (255, 0, 255), 3)
                    cv2.putText(img, '%.0f deg' % ln['angle_deg'], (int(ln['p2'][0] * s) + 6, int(ln['p2'][1] * s) + 16),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 0, 255), 2)
            for dt in dots:
                if 'centre' in dt:
                    cv2.circle(img, (int(dt['centre'][0] * s), int(dt['centre'][1] * s)), max(6, int(dt['diam_px'] * s)), (0, 200, 255), 2)
            for cr in crosses:
                if 'centre_m' in cr and floor is not None:
                    for b in cr['bars']:
                        pts = floor.to_pixel([b[0] + [], [(b[0][0] + b[1][0]) / 2, (b[0][1] + b[1][1]) / 2], b[1]]) * s
                        cv2.polylines(img, [pts.astype('int32').reshape(-1, 1, 2)], False, (255, 255, 0), 4)
                    cx, cy = (floor.to_pixel([cr['centre_m']])[0] * s).astype(int)
                    cv2.circle(img, (int(cx), int(cy)), 14, (0, 255, 0), 4)
                    cv2.putText(img, 'cross %.2f, %.2f m' % tuple(cr['centre_m']), (int(cx) + 18, int(cy) - 10),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
            for tg in tags:
                p = [(int(x * s), int(y * s)) for x, y in tg['corners']]
                for k in range(4):
                    cv2.line(img, p[k], p[(k + 1) % 4], (0, 255, 0) if k else (0, 0, 255), 2)
                cx, cy = (int(v * s) for v in tg['centre'])
                cv2.putText(img, '%s #%d' % (tg['family'], tg['id']), (cx - 40, cy - int(tg['side_px'] * s / 2) - 8),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)
            ok, jpg = cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, 80])
            if ok:
                write_atomic(os.path.join(a.out_dir, 'frame.jpg'), jpg.tobytes())


if __name__ == '__main__':
    main()
