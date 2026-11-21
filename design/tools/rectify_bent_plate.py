"""Rectify photo 20261121-091432-Ventilate.jpg (the bottom bent plate) to a true
plan view in the plate's own frame, using the four corners of the wheel-end arm
and Eric's numbers (40 wide, long edge 62, short edge 45, symmetric about the red line).

Plate frame (mm): a = along the wheel-end arm, 0 at its end edge, + toward the bend;
c = across, -20 on the short (inner) edge, +20 on the long (outer) edge.
Output: a PNG at PX px/mm covering a = -5..115, c = -60..30 (so the other arm fits).
"""
import sys, cv2, numpy as np
src, out = sys.argv[1], sys.argv[2]
img = cv2.imread(src)                      # cv2 ignores EXIF; the file is stored landscape
h, w = img.shape[:2]
# corner picks were made on the EXIF-rotated 1200x1600 copy; map them back
k = 3024 / 1200
def raw(x, y):                              # rotated (portrait) -> stored (landscape) pixel
    X, Y = x * k, y * k
    return (Y, 3024 - X) if w > h else (X, Y)
pick = {  # portrait 1200x1600 pixel picks
    'A': (100, 318),   # wheel end, short-edge corner   (a=0,  c=-20)
    'B': (607, 150),   # wheel end, long-edge corner    (a=0,  c=+20)
    'R': (868, 915),   # red line, outer (long) end     (a=62, c=+20)
    'L': (298, 905),   # red line, inner (short) end    (a=45, c=-20)
}
model = {'A': (0, -20), 'B': (0, 20), 'R': (62, 20), 'L': (45, -20)}
PX, A0, A1, C0, C1 = 10, -5, 115, -60, 30
def to_px(a, c): return ((c - C0) * PX, (a - A0) * PX)
srcp = np.float32([raw(*pick[n]) for n in 'ABRL'])
dstp = np.float32([to_px(*model[n]) for n in 'ABRL'])
H = cv2.getPerspectiveTransform(srcp, dstp)
W, Hh = int((C1 - C0) * PX), int((A1 - A0) * PX)
rect = cv2.warpPerspective(img, H, (W, Hh))
cv2.imwrite(out, rect)
print(out, rect.shape)
