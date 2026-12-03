#!/usr/bin/env python3
"""Calibrate heimdall's downward camera with a ChArUco board: the lens, and where the floor is.

    T="uv run --with numpy --with opencv-contrib-python-headless pis/tools/floor_cam_cal.py"
    $T collect [--secs 300]     # keep every full frame that shows the board (move it about, tilt it)
    $T solve [--flat FILE]      # lens model from all kept frames; floor plane from the flat one

The board (Eric, 2026-12-02): 5 x 7 squares, DICT_5X5_100, squares 37 mm, markers 28 mm, lying on
the floor its top 1/8 inch (3.2 mm) up. Frames come from http://golem.home/tags/full.jpg
(1920 x 1080, written every 2 s by tag_camera.py). Kept frames: pis/scratch/data/floorcam/.

solve writes pis/slam/floorcam_cal.json: camera matrix and distortion, and the floor plane in the
camera's frame (from the flat frame; default: the last kept frame), the camera's height above the
floor, and its tilt. With those, any pixel of something lying on the floor has a position on the
floor relative to the point straight below the camera (`pixel_to_floor`).
"""
import argparse
import glob
import json
import math
import os
import time
import urllib.request

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
DIR = os.path.join(HERE, '..', 'scratch', 'data', 'floorcam')
OUT = os.path.join(HERE, '..', 'slam', 'floorcam_cal.json')
URL = 'http://golem.home/tags/full.jpg'
BOARD_UP = 0.125 * 0.0254          # the board's top above the floor, m
D = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_5X5_100)
BOARD = cv2.aruco.CharucoBoard((5, 7), 0.037, 0.028, D)   # 5 x 7 squares (seen from the overhead camera; Eric said 5x5)
DET = cv2.aruco.CharucoDetector(BOARD)


def find(img):
    gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY) if img.ndim == 3 else img
    cc, ci, mc, mi = DET.detectBoard(gray)
    n = 0 if ci is None else len(ci)
    return cc, ci, n, 0 if mi is None else len(mi)


def collect(secs):
    os.makedirs(DIR, exist_ok=True)
    t0, last, kept = time.time(), None, 0
    while time.time() - t0 < secs:
        try:
            buf = urllib.request.urlopen(URL + '?%d' % time.time(), timeout=5).read()
        except Exception as exc:
            print('no frame: %s' % exc); time.sleep(2); continue
        if buf == last:
            time.sleep(0.5); continue
        last = buf
        img = cv2.imdecode(np.frombuffer(buf, np.uint8), cv2.IMREAD_COLOR)
        cc, ci, n, nm = find(img)
        stamp = time.strftime('%H%M%S')
        print('%s: %d markers, %d corners%s' % (stamp, nm, n, ' -> kept' if n >= 8 else ''), flush=True)
        if n >= 8:
            open(os.path.join(DIR, 'cal_%s.jpg' % stamp), 'wb').write(buf); kept += 1
        time.sleep(1.0)
    print('kept %d frames in %s' % (kept, DIR))


def solve(flat):
    files = sorted(glob.glob(os.path.join(DIR, 'cal_*.jpg')))
    obj, imgp, used, size = [], [], [], None
    for f in files:
        img = cv2.imread(f)
        size = img.shape[1], img.shape[0]
        cc, ci, n, _ = find(img)
        if n < 8:
            continue
        o, i = BOARD.matchImagePoints(cc, ci)
        obj.append(o); imgp.append(i); used.append(f)
    if not used:
        raise SystemExit('no usable frames in ' + DIR)
    print('%d frames with the board' % len(used))
    flags = 0
    if len(used) < 6:
        # Few views: hold the distortion to the first two radial terms, or the fit runs away.
        flags = cv2.CALIB_FIX_K3 | cv2.CALIB_ZERO_TANGENT_DIST
    rms, K, dist, rvecs, tvecs = cv2.calibrateCamera(obj, imgp, size, None, None, flags=flags)
    print('lens fit: %.2f px rms; fx %.0f fy %.0f cx %.0f cy %.0f; distortion %s' % (rms, K[0, 0], K[1, 1], K[0, 2], K[1, 2], np.round(dist.ravel(), 3)))
    k = used.index(flat) if flat in used else len(used) - 1
    R, _ = cv2.Rodrigues(rvecs[k]); t = tvecs[k].ravel()
    n = R[:, 2]                                   # the board's normal in the camera frame
    d_board = float(n @ t)                        # distance from the camera to the board's plane
    if d_board < 0:
        n, d_board = -n, -d_board
    d_floor = d_board + BOARD_UP
    tilt = math.degrees(math.acos(abs(n[2])))     # optical axis against straight down
    print('flat frame %s: camera %.1f mm above the board, %.1f mm (%.2f in) above the floor; optical axis %.1f deg from straight down'
          % (os.path.basename(used[k]), d_board * 1000, d_floor * 1000, d_floor / 0.0254, tilt))
    json.dump({'when': time.strftime('%Y-%m-%d %H:%M'), 'image_size': list(size), 'rms_px': rms,
               'K': K.tolist(), 'dist': dist.ravel().tolist(), 'frames': [os.path.basename(f) for f in used],
               'flat_frame': os.path.basename(used[k]), 'floor_normal_cam': n.tolist(), 'floor_dist_m': d_floor,
               'board_R': R.tolist(), 'board_t': t.tolist(), 'tilt_deg': tilt}, open(OUT, 'w'), indent=1)
    print('wrote', os.path.relpath(OUT))


def pixel_to_floor(cal, u, v):
    """Where on the floor (m, in the camera frame: x right in the picture, y down, z along the axis)
    the ray through pixel (u, v) meets it."""
    K, dist = np.array(cal['K']), np.array(cal['dist'])
    p = cv2.undistortPoints(np.array([[[u, v]]], np.float64), K, dist).ravel()
    ray = np.array([p[0], p[1], 1.0])
    n, d = np.array(cal['floor_normal_cam']), cal['floor_dist_m']
    return ray * (d / float(n @ ray))


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('what', choices=['collect', 'solve'])
    ap.add_argument('--secs', type=float, default=300)
    ap.add_argument('--flat', default='', help='the kept frame with the board lying flat (default: the last)')
    a = ap.parse_args()
    collect(a.secs) if a.what == 'collect' else solve(os.path.join(DIR, a.flat) if a.flat else '')
