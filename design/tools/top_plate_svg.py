"""Top-down dimensioned drawing of the aluminium top plate and the five LEGO plates on it,
oriented like photo photos/Top-20261129-113750-Topplate-mounting.jpg (Eric, 2026-11-29).
For review before it goes into the 3D model.

Usage: python3 tools/top_plate_svg.py > scratch/top_plate/plan.svg     (from design/)

Frame: origin at the white centre mark (centre hole of the centre LEGO plate), X to the right
and Y up as in the photo, mm. In this view the plate's long edges are left and right.
"""

# ---- numbers ----  (L = LEGO grid, exact; T = drill template; P = read off the photo, to check)
U = 8                                  # L: LEGO pitch
PLATE_W, PLATE_L = 273.0, 308.0        # P: aluminium plate, short x long. frame.scad assumed 272 x 312.6
OFFSET = (0.0, 0.0)                    # P: plate centre relative to the centre mark (photo: within ~2 mm)
OPPOSITE = "mirror"                    # the four unused holes: straight across to the plate's other end (Eric, 2026-11-29); or "diagonal"

# drill template, parts/plate_template/plate_template.scad: holes 52.3 in from the side edge
# (here the top and bottom edges), 6.5 and 25.5 in from the end edge (here left and right)
ch_half, clr, ledge_len, gusset_t, tx_outer = 16, 0.3, 40, 6, 32
hole_u = ch_half + (ch_half + clr) + ledge_len / 2          # 52.3
hole_off = (gusset_t / 2 + tx_outer / 2) / 2                # 9.5
hole_v = (ch_half - hole_off, ch_half + hole_off)           # 6.5, 25.5

# LEGO plates, 19 x 11 holes: (name, centre x, centre y, holes across, holes up)
plates = [("left", -11 * U, 0, 11, 19), ("centre", 0, 0, 11, 19), ("right", 11 * U, 0, 11, 19),
          ("top", 0, 15 * U, 19, 11), ("bottom", 0, -15 * U, 19, 11)]
PL = {p[0]: p for p in plates}
def holes(p):
    _, cx, cy, nx, ny = p
    return [(cx + (i - (nx - 1) / 2) * U, cy + (j - (ny - 1) / 2) * U) for i in range(nx) for j in range(ny)]
def edge(p):
    _, cx, cy, nx, ny = p
    return (cx - nx * U / 2, cy - ny * U / 2, cx + nx * U / 2, cy + ny * U / 2)

# screws in the LEGO plates, read off the photo: (plate, x, y)
fitted = [("top", -9 * U, 18 * U),      # left edge, third hole down from the top corner
          ("right", 16 * U, 9 * U),     # top right corner hole
          ("left", -16 * U, -9 * U),    # bottom left corner hole
          ("bottom", 9 * U, -18 * U)]   # right edge, third hole up from the bottom corner
def opposite(name, x, y):
    _, cx, cy, nx, ny = PL[name]
    if OPPOSITE == "diagonal":
        return (2 * cx - x, 2 * cy - y)
    return (2 * cx - x, y) if nx > ny else (x, 2 * cy - y)   # mirror to the other end of the plate
planned = [(n,) + opposite(n, x, y) for n, x, y in fitted]
for n, x, y in fitted + planned:
    assert (x, y) in holes(PL[n]), (n, x, y)

ax0, ay0 = OFFSET[0] - PLATE_W / 2, OFFSET[1] - PLATE_L / 2
ax1, ay1 = OFFSET[0] + PLATE_W / 2, OFFSET[1] + PLATE_L / 2
alu = [(sx * (PLATE_W / 2 - v) + OFFSET[0], sy * (PLATE_L / 2 - hole_u) + OFFSET[1])
       for sy in (1, -1) for sx in (-1, 1) for v in hole_v]
alu.sort(key=lambda p: (-p[1], p[0]))
for n, x, y in fitted + planned:
    assert ax0 + 4 < x < ax1 - 4 and ay0 + 4 < y < ay1 - 4, ("screw off the aluminium", n, x, y)
lx0, lx1, ly0, ly1 = -16.5 * U, 16.5 * U, -20.5 * U, 20.5 * U     # LEGO outline: 264 x 328

# ---- drawing ----
S = 2.55; ox, oy = 600, 560
def P(p): return (ox + p[0] * S, oy - p[1] * S)
o = []; A = o.append
def at(kw): return " ".join(f'{k.replace("_", "-")}="{v}"' for k, v in kw.items())
def rect(x0, y0, x1, y1, **kw):
    (a, b), (c, d) = P((x0, y1)), P((x1, y0))
    A(f'<rect x="{a:.1f}" y="{b:.1f}" width="{c-a:.1f}" height="{d-b:.1f}" {at(kw)}/>')
def circ(p, r, **kw):
    x, y = P(p); A(f'<circle cx="{x:.1f}" cy="{y:.1f}" r="{r*S:.1f}" {at(kw)}/>')
def text(p, t, dx=0, dy=0, anchor="middle", **kw):
    x, y = P(p); A(f'<text x="{x+dx:.1f}" y="{y+dy:.1f}" text-anchor="{anchor}" {at(kw)}>{t}</text>')
def line(p, q, **kw):
    (x1, y1), (x2, y2) = P(p), P(q)
    A(f'<line x1="{x1:.1f}" y1="{y1:.1f}" x2="{x2:.1f}" y2="{y2:.1f}" {at(kw)}/>')
TAG = {'L': '#1f4fd8', 'T': '#0a7d2c', 'P': '#c00'}
def dim(p, q, label, tag, off=(0, 0), side=-1):
    """Dimension between p and q, drawn offset by off (mm). side: label above/left (-1) or below/right (+1)."""
    p2, q2 = (p[0] + off[0], p[1] + off[1]), (q[0] + off[0], q[1] + off[1])
    for a, b in ((p, p2), (q, q2)):
        line(a, b, stroke="#999", stroke_width="0.8")
    col = TAG[tag]
    (x1, y1), (x2, y2) = P(p2), P(q2)
    A(f'<line x1="{x1:.1f}" y1="{y1:.1f}" x2="{x2:.1f}" y2="{y2:.1f}" stroke="{col}" stroke-width="1.3" marker-start="url(#a{tag})" marker-end="url(#a{tag})"/>')
    mx, my = (x1 + x2) / 2, (y1 + y2) / 2
    if abs(x1 - x2) < 1:
        tx = mx + (-6 if side < 0 else 15)
        A(f'<text x="{tx:.1f}" y="{my:.1f}" fill="{col}" text-anchor="middle" transform="rotate(-90 {tx:.1f} {my:.1f})">{label}</text>')
    else:
        A(f'<text x="{mx:.1f}" y="{my + (-6 if side < 0 else 16):.1f}" fill="{col}" text-anchor="middle">{label}</text>')
def f(v): return f"{v:+.1f}".replace("+", "+").replace(".0", "") if abs(v) > 1e-9 else "0"

A('<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 1700 1130" font-family="system-ui,sans-serif" font-size="13">')
A('<rect width="1700" height="1130" fill="#fff"/><defs>')
for k, c in TAG.items():
    A(f'<marker id="a{k}" viewBox="0 0 10 10" refX="9" refY="5" markerWidth="7" markerHeight="7" orient="auto-start-reverse"><path d="M0,0 L10,5 L0,10 z" fill="{c}"/></marker>')
A('</defs>')
A('<text x="20" y="30" font-size="20" font-weight="bold">Top plate, top view (oriented like photo 113750, the one without the lidar pavilion): for review</text>')
A('<text x="20" y="52" fill="#444">Dimensions in mm. <tspan fill="#1f4fd8" font-weight="bold">Blue</tspan> = LEGO grid, 8 mm pitch (exact). '
  '<tspan fill="#0a7d2c" font-weight="bold">Green</tspan> = from the drill template. '
  '<tspan fill="#c00" font-weight="bold">Red</tspan> = read off the photo, please measure.</text>')

# aluminium plate
rect(ax0, ay0, ax1, ay1, fill="#e6e9ec", stroke="#555", stroke_width="1.8")
# purple through-holes: landmarks only, approximate
for sy in (1, -1):
    circ((ax0 + 15, sy * (PLATE_L / 2 - 10)), 3.2, fill="#8a5bd6", fill_opacity="0.55", stroke="none")
text((ax0 + 15, PLATE_L / 2 - 10), "purple hole (ignored)", dx=-9, dy=21, anchor="start", fill="#6a45b0", font_size="11")
# LEGO plates
for p in plates:
    x0, y0, x1, y1 = edge(p)
    rect(x0 + 0.1, y0 + 0.1, x1 - 0.1, y1 - 0.1, fill="#2b2b2b", fill_opacity="0.82", stroke="#000", stroke_width="1.4", rx="3")
    for h in holes(p):
        circ(h, 2.4, fill="#5a5a5a", stroke="none")
for p in plates:
    n = p[0]
    lab = {"left": (-11 * U, -3 * U), "centre": (0, -4 * U), "right": (11 * U, -3 * U), "top": (0, 15 * U), "bottom": (0, -15 * U)}[n]
    x, y = P(lab)
    A(f'<rect x="{x-64:.1f}" y="{y-14:.1f}" width="128" height="20" rx="4" fill="#fff" fill-opacity="0.9"/>')
    text(lab, f"{n}: {p[3]} × {p[4]} holes", fill="#111", font_size="12")
# centre lines and centre mark
line((0, ly0 - 8), (0, ly1 + 8), stroke="#f2c200", stroke_dasharray="12 4 2 4", stroke_width="1")
line((lx0 - 8, 0), (lx1 + 8, 0), stroke="#f2c200", stroke_dasharray="12 4 2 4", stroke_width="1")
circ((0, 0), 3.4, fill="#fff", stroke="#f2c200", stroke_width="2")
text((0, 0), "centre mark (0, 0)", dx=12, dy=-8, anchor="start", fill="#fff", font_weight="bold")

# screws
names = {}
for i, p in enumerate(alu):
    names[f"A{i+1}"] = p
    circ(p, 3.8, fill="#cfd6dc", stroke="#0a7d2c", stroke_width="2")
    text(p, f"A{i+1}", dy=-13 if p[1] > 0 else 22, fill="#0a7d2c", font_weight="bold")
for i, (n, x, y) in enumerate(fitted):
    names[f"F{i+1}"] = (x, y)
    circ((x, y), 3.8, fill="#e8ecef", stroke="#ff7a00", stroke_width="2.2")
for i, (n, x, y) in enumerate(planned):
    names[f"N{i+1}"] = (x, y)
    circ((x, y), 3.8, fill="none", stroke="#ff7a00", stroke_width="2.2", stroke_dasharray="3 2")
lab_off = {"F1": (-12, -10, "end"), "F2": (12, -8, "start"), "F3": (-12, 16, "end"), "F4": (12, 16, "start"),
           "N1": (12, -10, "start"), "N2": (12, 16, "start"), "N3": (-12, -8, "end"), "N4": (-12, 16, "end")}
for k, (dx, dy, an) in lab_off.items():
    x, y = P(names[k])
    w = 22
    bx = x + dx - (w if an == "end" else 0 if an == "start" else w / 2)
    A(f'<rect x="{bx-2:.1f}" y="{y+dy-12:.1f}" width="{w+4}" height="16" rx="3" fill="#fff" fill-opacity="0.92"/>')
    A(f'<text x="{x+dx:.1f}" y="{y+dy:.1f}" text-anchor="{an}" fill="#c25400" font-weight="bold">{k}</text>')

# dimensions: overall
dim((ax0, ay0), (ax1, ay0), f"{PLATE_W:g} aluminium plate ({(PLATE_W-(lx1-lx0))/2:g} wider than the LEGO on each side)", 'P', off=(0, ly0 - ay0 - 16), side=1)
dim((lx0, ly0), (lx1, ly0), f"{lx1-lx0:g} = 33 LEGO units (three plates)", 'L', off=(0, -40), side=1)
dim((ax0, ay0), (ax0, ay1), f"{PLATE_L:g} aluminium plate (the LEGO overhangs it by {(ly1-ly0-PLATE_L)/2:g} at each end)", 'P', off=(-30, 0))
dim((lx0, ly0), (lx0, ly1), f"{ly1-ly0:g} = 41 LEGO units (11 + 19 + 11)", 'L', off=(-58, 0))
dim((-9.5 * U, ly1), (9.5 * U, ly1), "152 = 19 units", 'L', off=(0, 14))
dim((lx1, -9.5 * U), (lx1, 9.5 * U), "152 = 19 units", 'L', off=(34, 0), side=1)
dim((9.5 * U, ly0), (9.5 * U, -9.5 * U), "88 = 11 units", 'L', off=(66, 0), side=1)
# aluminium screws: from the plate edges (top right corner)
a_out, a_in = alu[3], alu[2]
dim((a_in[0], a_in[1]), (a_out[0], a_out[1]), "19", 'T', off=(0, -14), side=1)
dim((a_out[0], a_out[1]), (ax1, a_out[1]), f"{hole_v[0]:g}", 'T', off=(0, 22))
dim((ax1, a_out[1]), (ax1, ay1), f"{hole_u:g} from the edge", 'T', off=(16, 0), side=1)
# the same at the bottom left, as a check on the pattern
b_out, b_in = alu[4], alu[5]
dim((ax0, b_out[1]), (b_in[0], b_in[1]), f"{hole_v[1]:g}", 'T', off=(0, -14), side=1)
# table
tx, ty = 1070, 110
A(f'<text x="{tx}" y="{ty}" font-size="15" font-weight="bold">Screw positions from the centre mark (X right, Y up)</text>')
rows = [("", "X", "Y", "where", "#000", True)]
for k, p in names.items():
    if k[0] == "A":
        rows.append((k, f(p[0]), f(p[1]), "plate to top bracket (template)", "#0a7d2c", False))
where = {"F1": "top plate, left edge, 3rd hole down", "F2": "right plate, top right corner", "F3": "left plate, bottom left corner",
         "F4": "bottom plate, right edge, 3rd hole up"}
for i, (n, x, y) in enumerate(fitted):
    rows.append((f"F{i+1}", f(x), f(y), where[f"F{i+1}"] + f"  ({x/U:+g}, {y/U:+g} units)", "#c25400", False))
for i, (n, x, y) in enumerate(planned):
    rows.append((f"N{i+1}", f(x), f(y), f"{n} plate, across from F{i+1}  ({x/U:+g}, {y/U:+g} units)", "#c25400", False))
for i, (k, x, y, w, col, bold) in enumerate(rows):
    yy = ty + 26 + i * 21
    fw = ' font-weight="bold"' if bold else ''
    A(f'<text x="{tx}" y="{yy}" fill="{col}" font-weight="bold">{k}</text>')
    A(f'<text x="{tx+86}" y="{yy}" text-anchor="end"{fw}>{x}</text><text x="{tx+146}" y="{yy}" text-anchor="end"{fw}>{y}</text>')
    A(f'<text x="{tx+166}" y="{yy}" fill="#333"{fw}>{w}</text>')
yy = ty + 26 + len(rows) * 21 + 14
legend = [("#0a7d2c", "", "A1 to A8: button-head screws, aluminium plate to the top brackets"),
          ("#ff7a00", "", "F1 to F4: screws fitted now, in LEGO holes"),
          ("#ff7a00", "3 2", "N1 to N4: holes with no screw yet, straight across the plate from F1 to F4")]
for i, (col, dash, t) in enumerate(legend):
    d = f' stroke-dasharray="{dash}"' if dash else ''
    A(f'<circle cx="{tx+8}" cy="{yy + i*22 - 4}" r="7" fill="#e8ecef" stroke="{col}" stroke-width="2.2"{d}/>')
    A(f'<text x="{tx+26}" y="{yy + i*22}">{t}</text>')
yy += len(legend) * 22 + 22
notes = [
 "To check (red):",
 f"1. Aluminium plate size. The photo reads about {PLATE_W:g} × {PLATE_L:g};",
 "    the 3D model had assumed 272 × 312.6.",
 "2. The centre mark is at the middle of the aluminium plate.",
 "    The photo agrees to within about 2 mm.",
 "3. N1 to N4 are at the other end of each plate from its fitted",
 "    screw, on the same outer edge (your marked-up drawing).",
 "A1 to A8 are placed from the plate's edges with the template's",
 "numbers, so their X, Y above move with the plate size.",
 "In this view the top and bottom edges are the robot's sides",
 "(the template's 52.3 is measured in from the side edge).",
]
for i, t in enumerate(notes):
    bold = ' font-weight="bold"' if i == 0 else ''
    A(f'<text x="{tx}" y="{yy + i * 20}" fill="{"#c00" if i == 0 else "#222"}"{bold}>{t}</text>')
A('</svg>')
print("\n".join(o))
