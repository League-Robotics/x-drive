#!/usr/bin/env python3
"""Centre the robot on a chalk line on the floor, seen by heimdall's downward camera, by strafing.

    uv run --with numpy --with opencv-python-headless pis/tools/line_centre.py [--col 460]

The line must run roughly along the robot's heading (up the picture). Each step: fetch
http://golem.home/tags/frame.jpg (960 x 540), find the brightest thin vertical stripe across rows
150 to 380 (a top-hat filter, then a straight-line fit through each row's peak), compare where it
crosses row 380 with --col (the robot's centreline in the picture: midway between the front
wheels), and strafe by that much. Stops within 4 px. Prints the line's tilt in the picture.
"""
import argparse, json, subprocess, time, urllib.request, math
import numpy as np, cv2

ap = argparse.ArgumentParser()
ap.add_argument('--col', type=float, default=460.0)
ap.add_argument('--m-per-px', type=float, default=0.00044, help='at row 380, from the front wheels 0.36 m apart over 820 px')
a = ap.parse_args()


def frame():
    time.sleep(1.2)                              # the picture is written twice a second; let the robot settle
    buf = urllib.request.urlopen('http://golem.home/tags/frame.jpg?%d' % time.time(), timeout=5).read()
    return cv2.imdecode(np.frombuffer(buf, np.uint8), cv2.IMREAD_GRAYSCALE)


def find_line(g):
    th = cv2.morphologyEx(g, cv2.MORPH_TOPHAT, cv2.getStructuringElement(cv2.MORPH_RECT, (25, 1)))
    rows, cols = [], []
    for r in range(150, 381, 5):
        p = cv2.GaussianBlur(th[r:r + 5].mean(0).astype(np.float32).reshape(1, -1), (9, 1), 0).ravel()
        c = int(np.argmax(p))
        if p[c] > 12 and p[c] > 3 * np.median(p):
            rows.append(r + 2); cols.append(c)
    if len(rows) < 12:
        return None
    rows, cols = np.array(rows), np.array(cols, float)
    k = np.polyfit(rows, cols, 1)
    keep = np.abs(np.polyval(k, rows) - cols) < 8
    k = np.polyfit(rows[keep], cols[keep], 1)
    return float(np.polyval(k, 380)), math.degrees(math.atan(k[0])), int(keep.sum())


for step in range(8):
    f = find_line(frame())
    if f is None:
        print('step %d: no line found' % step); break
    x, tilt, n = f
    off = x - a.col
    print('step %d: line at column %.1f at row 380 (%d rows), tilt %.1f deg; off by %.1f px = %.1f cm' % (step, x, n, tilt, off, off * a.m_per_px * 100))
    if abs(off) < 4:
        print('centred'); break
    # left in the picture is the robot's left (+y in base_link)
    dy = -off * a.m_per_px
    subprocess.run(['./pis/thor.sh', '/opt/xdrive_base/xd goto 0 %.4f 0 --base --v 0.05' % dy], capture_output=True)
nav = json.load(urllib.request.urlopen('http://192.168.4.100/api/nav', timeout=5))
print('pose in the shop', nav['pose'], 'fit', nav['loc'].get('score'))
