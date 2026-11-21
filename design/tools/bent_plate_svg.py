"""Plan drawing of the goBILDA 1108-0002-0003 bent plate (from its STEP outline JSON),
with the chassis plate that covers its inner arm, and the beam-socket footprint.

Placement (Eric, 2026-11-21, photo 091432): the chassis plate covers the inner arm's
end; its edge crosses the arm through the arm's Ø14 hole, cutting the two oblong
slots either side of it in half. The socket stands on the exposed plate from that
edge toward the bend. The tab runs along the wheel arm to the two end-corner screws.
Usage: python3 tools/bent_plate_svg.py > scratch/bent_plate/plan.svg
"""
import json, math
d = json.load(open('vendor/gobilda/1108-0002-0003.outline.json'))
W = [[(p[0], p[2]) for p in w['pts']] for w in d['wires']]
# rotate into the chassis-arm frame: origin at the bend Ø14 hole, +x along the chassis arm
def _c(w): xs, ys = zip(*w); return ((max(xs) + min(xs)) / 2, (max(ys) + min(ys)) / 2)
_big = [_c(w) for w, m in zip(W, d['wires']) if not m['outer'] and abs(max(p[0] for p in w) - min(p[0] for p in w) - 14) < 0.3]
_b = min(_big, key=lambda p: abs(p[0])); _r = max(_big, key=lambda p: p[0])
_l = math.dist(_b, _r); _ux, _uy = (_r[0] - _b[0]) / _l, (_r[1] - _b[1]) / _l
W = [[((x - _b[0]) * _ux + (y - _b[1]) * _uy, -(x - _b[0]) * _uy + (y - _b[1]) * _ux) for x, y in w] for w in W]
outer = [w for w, m in zip(W, d['wires']) if m['outer']][0]
holes = [w for w, m in zip(W, d['wires']) if not m['outer']]
def centre(w): xs, ys = zip(*w); return ((max(xs) + min(xs)) / 2, (max(ys) + min(ys)) / 2)
def size(w): xs, ys = zip(*w); return max(max(xs) - min(xs), max(ys) - min(ys))
big = sorted([centre(h) for h in holes if abs(size(h) - 14) < 0.2])
hL, hB, hR = big[0], min(big, key=lambda p: abs(p[0])), big[-1]     # wheel arm, bend, chassis arm
def sub(a, b): return (a[0] - b[0], a[1] - b[1])
def add(a, b): return (a[0] + b[0], a[1] + b[1])
def mul(a, k): return (a[0] * k, a[1] * k)
def unit(a): l = math.hypot(*a); return (a[0] / l, a[1] / l)
def perp(a): return (-a[1], a[0])
u = unit(sub(hR, hB))          # chassis arm axis, bend -> chassis end
w = unit(sub(hL, hB))          # wheel arm axis, bend -> wheel end
collar, arm_w = 40.6, 40.0     # beam_socket.scad outer; plate width
# socket collar: from the chassis-plate edge (through hR, perpendicular to u) back toward the bend
c0 = hR; c1 = add(hR, mul(u, -collar))
col = [add(c0, mul(perp(u), collar / 2)), add(c0, mul(perp(u), -collar / 2)),
       add(c1, mul(perp(u), -collar / 2)), add(c1, mul(perp(u), collar / 2))]
beam_c = add(hR, mul(u, -collar / 2))
# wheel-arm end-corner holes (screws): 16 along past the Ø14 hole, 16 either side
scr = [add(add(hL, mul(w, 16)), mul(perp(w), s * 16)) for s in (-1, 1)]
hole_c = [centre(h) for h in holes]
for s in scr:
    assert min(math.dist(s, c) for c in hole_c) < 0.3, f"no plate hole at screw {s}"
wend = add(hL, mul(w, 20))
tab = [add(hB, mul(perp(w), arm_w / 2)), add(wend, mul(perp(w), arm_w / 2)),
       add(wend, mul(perp(w), -arm_w / 2)), add(hB, mul(perp(w), -arm_w / 2))]
# chassis plate: everything beyond the edge line, drawn as a big rectangle
ch = [add(add(hR, mul(perp(u), s * 45)), mul(u, t)) for s, t in ((1, 0), (-1, 0), (-1, 70), (1, 70))]
ch = [ch[0], ch[1], ch[2], ch[3]]

S, ox, oy = 6.0, 420, 420
def P(p): return (ox + p[0] * S, oy - p[1] * S)
def poly(pts, **kw):
    a = " ".join(f"{P(p)[0]:.1f},{P(p)[1]:.1f}" for p in pts)
    attrs = " ".join(f'{k.replace("_", "-")}="{v}"' for k, v in kw.items())
    return f'<polygon points="{a}" {attrs}/>'
o = []
A = o.append
A('<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 1100 860" font-family="system-ui,sans-serif" font-size="15">')
A('<rect width="1100" height="860" fill="#fff"/>')
A('<defs><pattern id="hatch" width="8" height="8" patternUnits="userSpaceOnUse" patternTransform="rotate(45)"><line x1="0" y1="0" x2="0" y2="8" stroke="#8a6d3b" stroke-width="2"/></pattern>'
  '<marker id="ar" viewBox="0 0 10 10" refX="5" refY="5" markerWidth="7" markerHeight="7" orient="auto-start-reverse"><path d="M0,0 L10,5 L0,10 z" fill="#c00"/></marker></defs>')
# bent plate with holes (evenodd)
path = " ".join("M" + " L".join(f"{P(p)[0]:.1f},{P(p)[1]:.1f}" for p in wr) + " Z" for wr in [outer] + holes)
A(f'<path d="{path}" fill="#d5dade" fill-rule="evenodd" stroke="#333" stroke-width="1.2"/>')
# hidden (covered) part of the bent plate: redraw dashed inside chassis region via clip
A('<clipPath id="chclip">' + poly(ch) + '</clipPath>')
A(f'<g clip-path="url(#chclip)"><path d="{path}" fill="#d5dade" fill-rule="evenodd" stroke="#333" stroke-width="1.2" stroke-dasharray="5 4"/></g>')
A(poly(ch, fill="url(#hatch)", fill_opacity="0.55", stroke="#8a6d3b", stroke_width="2"))
# symmetry (red) line
r0, r1 = add(hB, mul(unit(add(u, w)), -30)), add(hB, mul(unit(add(u, w)), 30))
A(f'<line x1="{P(r0)[0]:.1f}" y1="{P(r0)[1]:.1f}" x2="{P(r1)[0]:.1f}" y2="{P(r1)[1]:.1f}" stroke="#d00" stroke-width="2"/>')
# socket footprint (v3): the whole bent-plate outline; the part over the chassis flat is stepped up
A('<clipPath id="stepclip">' + poly(ch) + '</clipPath>')
A(poly(outer, fill="#3fae4a", fill_opacity="0.22", stroke="#2a8a34", stroke_width="3"))
A('<g clip-path="url(#stepclip)">' + poly(outer, fill="#1d6b26", fill_opacity="0.35", stroke="none") + '</g>')
A(poly(col, fill="#3fae4a", fill_opacity="0.35", stroke="#1d6b26", stroke_width="3"))
b = [add(add(beam_c, mul(perp(u), sy * 16)), mul(u, sx * 16)) for sx, sy in ((1, 1), (1, -1), (-1, -1), (-1, 1))]
A(poly(b, fill="none", stroke="#555", stroke_width="2.5"))
blue = [add(add(hL, mul(w, -k)), mul(perp(w), s)) for k in (8, 16) for s in (-16, 16)] + \
       [add(add(hR, mul(u, k)), mul(perp(u), s)) for k in (8, 16) for s in (-16, 16)]
for s in blue:
    assert min(math.dist(s, c) for c in hole_c) < 0.3, f"no plate hole at {s}"
for pts, col_ in ((scr, "#c00"), (blue, "#1f4fd8")):
    for s in pts:
        x, y = P(s); A(f'<circle cx="{x:.1f}" cy="{y:.1f}" r="{3.6*S:.1f}" fill="none" stroke="{col_}" stroke-width="2.5"/>')
# dimensions
def dim(p, q, label, off):
    p2, q2 = add(p, off), add(q, off)
    (x1, y1), (x2, y2) = P(p2), P(q2)
    A(f'<line x1="{x1:.1f}" y1="{y1:.1f}" x2="{x2:.1f}" y2="{y2:.1f}" stroke="#c00" stroke-width="1.6" marker-start="url(#ar)" marker-end="url(#ar)"/>')
    A(f'<text x="{(x1+x2)/2:.1f}" y="{(y1+y2)/2 - 7:.1f}" fill="#c00" text-anchor="middle" font-weight="bold">{label}</text>')
Dd = math.dist(beam_c, mul(add(scr[0], scr[1]), 0.5))
def lab(p, t, dx=0, dy=0, anchor="middle", color="#222", bold=False):
    x, y = P(p); A(f'<text x="{x+dx:.1f}" y="{y+dy:.1f}" text-anchor="{anchor}" fill="{color}"{" font-weight=\"bold\"" if bold else ""}>{t}</text>')
lab(add(hR, mul(u, 40)), "chassis plate", dy=-150, bold=True, color="#6b5326")
lab(add(hR, mul(u, 40)), "(lies on top, covers", dy=-132, color="#6b5326")
lab(add(hR, mul(u, 40)), "this end of the bent plate)", dy=-114, color="#6b5326")
lab(beam_c, "beam", dy=-4, bold=True); lab(beam_c, "socket collar", dy=14, color="#1d6b26")
lab(add(hL, mul(w, 4)), "foot", color="#2a8a34", bold=True)
lab(scr[1], "screw", dx=0, dy=-28, color="#c00"); lab(scr[0], "screw", dy=-28, color="#c00")
lab(r0, "symmetry line (your red line)", dx=8, dy=18, anchor="start", color="#d00")
lab(hR, "chassis-plate edge: through the Ø14 hole,", dx=0, dy=170, color="#6b5326")
lab(hR, "along the middle of the two slots", dx=0, dy=188, color="#6b5326")
A('<text x="20" y="30" font-size="19" font-weight="bold">Beam socket v3 on the top bent plate (goBILDA 1108-0002-0003), seen from above, to scale</text>')
rows = ["Grey: the bent plate, outline and holes from goBILDA's STEP. Dashed where the chassis plate covers it.",
        "Brown hatch: the chassis plate lying on top. Its edge crosses the inner arm through the Ø14 hole (your two oval slots, cut in half).",
        f"Dark green: socket collar ({collar} square), standing on the exposed plate from that edge toward the bend; beam (32 square) inside.",
        "Light green: the socket's foot = the bent plate's outline. Dark green: the part over the chassis flat, stepped up 2.5 mm.",
        "Red: the two motor screws (lengthen). Blue: screws joining the plate to the flat (lengthen), and wheel-arm holes to punch through."]
for i, t in enumerate(rows): A(f'<text x="20" y="{740 + i * 22}">{t}</text>')
A('</svg>')
print("\n".join(o))
import sys
print(f"D (beam centre to screw line) = {Dd:.2f}, E = {math.dist(*scr):.2f}, arm angle = {math.degrees(math.acos(u[0]*w[0]+u[1]*w[1])):.1f}", file=sys.stderr)
