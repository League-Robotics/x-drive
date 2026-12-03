#!/usr/bin/env python3
"""Where a straight chalk line on the floor is, in the shop frame, from heimdall's downward camera.

    uv run --with numpy --with opencv-python-headless pis/tools/line_measure.py

The robot must stand with the line in view running up the picture. At two spots 10 cm apart
sideways (strafing left between them) it finds the line's column at row ROW; the shift gives metres
per pixel at that row, and the column against the robot's centreline gives the line's sideways
offset. With the robot's shop pose (the lidar localiser), that is the line's position. Run it once
facing each way along the line: the mean cancels any error in where the centreline is in the picture.
"""
import argparse, json, math, subprocess, time, urllib.request
import numpy as np, cv2

ap = argparse.ArgumentParser()
ap.add_argument('--rows', default='150,380', help='picture rows searched for the line, first,last')
ap.add_argument('--row', type=int, default=380, help='row at which the line is measured')
ap.add_argument('--centre', type=float, default=460.0, help="robot centreline column (midway between the front wheels)")
args = ap.parse_args()
ROW, CENTRE = args.row, args.centre
R0, R1 = (int(v) for v in args.rows.split(','))


def frame():
    time.sleep(1.5)
    buf = urllib.request.urlopen('http://golem.home/tags/frame.jpg?%d' % time.time(), timeout=5).read()
    return cv2.imdecode(np.frombuffer(buf, np.uint8), cv2.IMREAD_GRAYSCALE)


def line_col(g):
    th = cv2.morphologyEx(g, cv2.MORPH_TOPHAT, cv2.getStructuringElement(cv2.MORPH_RECT, (25, 1)))
    rows, cols = [], []
    for r in range(R0, R1 + 1, 5):
        p = cv2.GaussianBlur(th[r:r + 5].mean(0).astype(np.float32).reshape(1, -1), (9, 1), 0).ravel()
        c = int(np.argmax(p))
        if p[c] > 12 and p[c] > 3 * np.median(p):
            rows.append(r + 2); cols.append(c)
    if len(rows) < 10:
        return None
    rows, cols = np.array(rows), np.array(cols, float)
    # Stray bright bits (wheel parts, the cable) win a row now and then: start from the columns'
    # median, keep rows near it, fit, and keep rows near the fit.
    keep = np.abs(cols - np.median(cols)) < 20
    for _ in range(2):
        if keep.sum() < 8:
            return None
        k = np.polyfit(rows[keep], cols[keep], 1)
        keep = np.abs(np.polyval(k, rows) - cols) < 6
    return float(np.polyval(k, ROW)), math.degrees(math.atan(k[0]))


def pose():
    n = json.load(urllib.request.urlopen('http://192.168.4.100/api/nav', timeout=5))
    return n['pose'], n['loc'].get('score')


def avg(n=3):
    out = [line_col(frame()) for _ in range(n)]
    out = [o for o in out if o]
    return (float(np.mean([o[0] for o in out])), float(np.mean([o[1] for o in out]))) if out else None


a = avg(); p1, s1 = pose()
subprocess.run(['./pis/thor.sh', '/opt/xdrive_base/xd goto 0 0.10 0 --base --v 0.08'], capture_output=True)
b = avg(); p2, s2 = pose()
if not (a and b):
    raise SystemExit('line not found: %s %s' % (a, b))
moved = math.hypot(p2[0] - p1[0], p2[1] - p1[1])
mpp = moved / (b[0] - a[0])                       # strafing left moves a line on the left to the right
lat = (CENTRE - b[0]) * mpp                       # + = the line is to the robot's left
x, y, th = p2
lx, ly = x - math.sin(th) * lat, y + math.cos(th) * lat
print('heading %.1f deg; moved %.3f m; line column %.1f -> %.1f (tilt %.1f deg); %.2f mm per px; line %.3f m to the left of the centreline'
      % (math.degrees(th), moved, a[0], b[0], b[1], mpp * 1000, lat))
print('line passes through shop (%.3f, %.3f); localiser fit %.2f' % (lx, ly, s2))
