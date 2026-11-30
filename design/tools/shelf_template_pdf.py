"""Paper template for cutting and drilling the second shelf: two US Letter pages, full size.
Tape one on each half of the blank plate, cut out the corners, drill the holes (Eric, 2026-11-29).

Usage (from design/):
  uv run --with reportlab python tools/shelf_template_pdf.py scratch/shelf/shelf_template.pdf

The shelf is the top plate's outline with a notch at each corner for the vertical, and the
same two holes per corner as the top plate (it sits on the same bracket, plate_template.scad).
Plate frame: x across the long dimension (side edges at x = +-L/2), y along the short one
(end edges at y = +-W/2). Each page is one half: a side edge, in to the centre line.

A Letter page is 279.4 long and cannot print right to its ends, so the last few mm of the
plate's 273 width are not on the paper. Each page has a line 5 mm in from each end edge instead.
"""
import sys
from reportlab.pdfgen import canvas
from reportlab.lib.units import mm

# ---- numbers (keep in step with assembly/frame.scad) ----
L, W = 308.0, 273.0            # PHOTO: the top plate, long x short
NOTCH = 33.0                   # vertical 32 + 1 clearance (PICK)
HOLE_U = 52.3                  # plate_template.scad: in from the side edge
HOLE_V = (6.5, 25.5)           # plate_template.scad: in from the end edge
HOLE_D = 4.5                   # as the top plate: M4 clearance
REF = 5.0                      # reference lines this far in from each end edge
OVER = 12.0                    # each page runs this far past the centre line

PW, PH = 215.9, 279.4
YCLIP = W / 2 - REF + 1.2      # printed lines stop here: 7 mm from the paper's ends
assert PH / 2 - YCLIP >= 6.9
X0 = (PW - (L / 2 + OVER)) / 2

def page(c, s, name):
    """s = -1: the half with the side edge at x = -L/2 (page left); s = +1: the other half."""
    ex = s * L / 2
    def X(x): return (X0 + (x + L / 2 if s < 0 else x + OVER)) * mm
    def Y(y): return (PH / 2 + y) * mm
    def line(x1, y1, x2, y2, w=0.2, dash=None, grey=0.0):
        c.setLineWidth(w * mm); c.setStrokeGray(grey); c.setDash(*(dash or ([], 0)))
        c.line(X(x1), Y(y1), X(x2), Y(y2))
    def text(x, y, t, size=8, rot=0, grey=0.0, bold=False, anchor="c"):
        c.saveState(); c.translate(X(x), Y(y)); c.rotate(rot)
        c.setFont("Helvetica-Bold" if bold else "Helvetica", size); c.setFillGray(grey)
        {"c": c.drawCentredString, "l": c.drawString, "r": c.drawRightString}[anchor](0, 0, t)
        c.restoreState()
    inx = lambda d: ex - s * d         # d mm in from this page's side edge

    # corner cut-outs (shaded first, so the lines print over them)
    for sy in (-1, 1):
        yn = sy * (W / 2 - NOTCH)
        c.setFillGray(0.86); c.setStrokeGray(1)
        p = c.beginPath(); p.moveTo(X(ex), Y(yn)); p.lineTo(X(inx(NOTCH)), Y(yn))
        p.lineTo(X(inx(NOTCH)), Y(sy * YCLIP)); p.lineTo(X(ex), Y(sy * YCLIP)); p.close()
        c.drawPath(p, stroke=0, fill=1)
        line(ex, yn, inx(NOTCH), yn, w=0.35)
        line(inx(NOTCH), yn, inx(NOTCH), sy * YCLIP, w=0.35)
        text(inx(NOTCH / 2), sy * (W / 2 - NOTCH / 2 - 3), "CUT OUT", 10, bold=True)
        text(inx(NOTCH / 2), sy * (W / 2 - NOTCH / 2 - 3) - 4.5, f"{NOTCH:g} x {NOTCH:g}", 8)
        text(inx(NOTCH / 2), sy * (W / 2 - NOTCH / 2 - 3) - 8.5, "from the corner", 7, grey=0.25)
        # holes
        for v in HOLE_V:
            hx, hy = inx(HOLE_U), sy * (W / 2 - v)
            c.setLineWidth(0.2 * mm); c.setStrokeGray(0); c.setDash([], 0)
            c.circle(X(hx), Y(hy), HOLE_D / 2 * mm, stroke=1, fill=0)
            line(hx - 6, hy, hx + 6, hy, w=0.12)
            line(hx, max(-YCLIP, hy - 6), hx, min(YCLIP, hy + 6), w=0.12)
            text(inx(HOLE_U + 9), hy - 1, f"{v:g} from the end edge", 7, anchor="l" if s < 0 else "r")
        yb = sy * (W / 2 - 25.5 - 11) + (4 if sy < 0 else 0)     # label inboard of the holes
        text(inx(HOLE_U), yb - 1, f"2 holes, drill {HOLE_D:g}", 8, bold=True)
        text(inx(HOLE_U), yb - 5, f"{HOLE_U:g} from the side edge", 7)
        # reference line near the end edge
        yr = sy * (W / 2 - REF)
        line(inx(NOTCH), yr, -s * OVER, yr, w=0.15, dash=([3, 2], 0), grey=0.3)
        text(inx(118), yr - sy * 2.2 - 1, f"this line is {REF:g} mm in from the plate's end edge", 7, grey=0.25)

    # side edge
    line(ex, -YCLIP, ex, YCLIP, w=0.35)
    text(ex + s * 3.2, 0, "SIDE EDGE OF THE PLATE: trim the paper on this line and lay it on the plate's edge", 8,
         rot=90, bold=True)
    # centre lines and joining marks
    line(0, -YCLIP, 0, YCLIP, w=0.2, dash=([8, 2, 1, 2], 0))
    text(-s * 3.5, 50, f"CENTRE OF THE PLATE: {L/2:g} from each side edge. The sheets meet here", 7.5, rot=90)
    line(inx(NOTCH + 4), 0, -s * OVER, 0, w=0.12, dash=([8, 2, 1, 2], 0), grey=0.3)
    text(inx(70), 1.2, "centre line between the end edges", 7, grey=0.25)
    for y in (-100, 0, 100):
        c.setLineWidth(0.2 * mm); c.setStrokeGray(0); c.setDash([], 0)
        c.circle(X(0), Y(y), 2.5 * mm, stroke=1, fill=0)
        line(-5, y, 5, y, w=0.2); line(0, y - 5, 0, y + 5, w=0.2)

    # print-scale checks
    xa, xb, ys = inx(34), inx(134), 22
    line(xa, ys, xb, ys, w=0.2)
    for i in range(11):
        xt = xa + (xb - xa) * i / 10
        line(xt, ys, xt, ys + (3 if i % 5 else 5), w=0.2)
    text((xa + xb) / 2, ys - 4, "this bar must measure 100.0 mm", 8, bold=True)
    xv = inx(18)
    line(xv, -50, xv, 50, w=0.2)
    for i in range(11):
        line(xv, -50 + 10 * i, xv - s * (3 if i % 5 else 5), -50 + 10 * i, w=0.2)
    text(xv + s * 2.5, 0, "100.0 mm", 8, rot=90, bold=True)

    # title block
    tx = inx(84)
    rows = [("X-Drive second shelf: cutting and drilling template", 11, True),
            (f"Sheet {name} of 2. Print at 100 % (\"actual size\"), not \"fit to page\".", 9, True),
            (f"Plate {L:g} x {W:g} mm, the same as the top plate.", 8, False),
            (f"Each corner: cut out {NOTCH:g} x {NOTCH:g} for the vertical; drill 2 x {HOLE_D:g}.", 8, False),
            ("1. Check both 100 mm bars with a ruler.", 8, False),
            ("2. Trim on the SIDE EDGE line. Lay that edge on the plate's side edge.", 8, False),
            (f"3. Slide it along until both dashed end lines are {REF:g} mm from the plate's ends.", 8, False),
            ("4. Tape it down. Do the same with the other sheet on the other side.", 8, False),
            (f"5. Check: hole centres on the two sheets are {L - 2*HOLE_U:g} mm apart across the plate.", 8, False)]
    for i, (t, size, bold) in enumerate(rows):
        text(tx, -40 - i * 5.2, t, size, bold=bold)
    c.showPage()

out = sys.argv[1]
c = canvas.Canvas(out, pagesize=(PW * mm, PH * mm))
c.setTitle("X-Drive second shelf template")
page(c, -1, "1")
page(c, +1, "2")
c.save()
print(f"{out}: 2 pages, plate {L:g} x {W:g}, notch {NOTCH:g}, holes {HOLE_U:g} / {HOLE_V[0]:g} / {HOLE_V[1]:g}")
