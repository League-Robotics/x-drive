"""Top-down dimensioned line drawing of the chassis, oriented like Eric's photo
20261121-093648-Framedetail.jpg: the closed end of the U (the 1123 flat) at the TOP,
open end at the bottom, seen from above. For review before the 3D model is changed.
Usage: python3 tools/chassis_plan_svg.py > scratch/chassis/plan.svg
"""
import math, re
lib = open('lib/gobilda_1108.scad').read()
def arr(name): return [tuple(map(float, p)) for p in re.findall(r'\[(-?[\d.]+), (-?[\d.]+)\]', re.search(name + r'\s*=\s*(\[\[.*?\]\]);', lib).group(1))]
outline = arr('bp_outline'); holes = arr('bp_all_holes')
ARM = 33.941

# ---- numbers ----  (M = Eric measured, V = vendor CAD, G = our guess)
ch_w, ch_len = 48, 288            # V: 1120-0011-0288
outer = 238                       # M: outer faces of the two channels ("about 238")
flat_len, flat_w = 240, 43        # V: 1123-0043-0240
cx = outer / 2 - ch_w / 2         # channel centre x (95)
y_end = ch_len / 2                # channel ends at +-144
flat_y0 = y_end - flat_w          # G: flat flush with the channel ends
arm_y = y_end - flat_w / 2        # G: inner arm centred under the flat (122.5)
hole_x = flat_len / 2             # flat's end edge = inner arm's Ø14 hole line (Eric, photo 091432)
bend_x = hole_x + ARM
collar = 40.6
beam_x = hole_x + collar / 2

def place(p, sx, sy):
    """bend frame -> plan. Inner arm points inward (toward x=0); wheel arm outward and toward the end (sy)."""
    x, y = p
    if sx > 0: x, y = -x, (y if sy > 0 else -y)        # rotate 180 (+ mirror) on the right
    else:      x, y = x, (y if sy > 0 else -y)         # mirror on the bottom-left
    return (sx * bend_x + x, sy * arm_y + y)
# check: top-left wheel arm must point up-left
w_tl = place((math.cos(math.radians(135)), math.sin(math.radians(135))), -1, 1)
assert w_tl[0] < -bend_x and w_tl[1] > arm_y

S = 1.55; ox, oy = 600, 560
def P(p): return (ox + p[0] * S, oy - p[1] * S)
o = []; A = o.append
def rect(x0, y0, x1, y1, **kw):
    (a, b), (c, d) = P((x0, y1)), P((x1, y0))
    at = " ".join(f'{k.replace("_", "-")}="{v}"' for k, v in kw.items())
    A(f'<rect x="{a:.1f}" y="{b:.1f}" width="{c-a:.1f}" height="{d-b:.1f}" {at}/>')
def poly(pts, **kw):
    at = " ".join(f'{k.replace("_", "-")}="{v}"' for k, v in kw.items())
    A('<polygon points="' + " ".join(f"{P(p)[0]:.1f},{P(p)[1]:.1f}" for p in pts) + f'" {at}/>')
def circ(p, r, **kw):
    at = " ".join(f'{k.replace("_", "-")}="{v}"' for k, v in kw.items())
    x, y = P(p); A(f'<circle cx="{x:.1f}" cy="{y:.1f}" r="{r*S:.1f}" {at}/>')
def text(p, t, dx=0, dy=0, anchor="middle", **kw):
    at = " ".join(f'{k.replace("_", "-")}="{v}"' for k, v in kw.items())
    x, y = P(p); A(f'<text x="{x+dx:.1f}" y="{y+dy:.1f}" text-anchor="{anchor}" {at}>{t}</text>')
TAG = {'M': '#0a7d2c', 'V': '#1f4fd8', 'G': '#c00'}
def dim(p, q, label, tag, off=(0, 0), ext=True):
    p2, q2 = (p[0] + off[0], p[1] + off[1]), (q[0] + off[0], q[1] + off[1])
    (x1, y1), (x2, y2) = P(p2), P(q2)
    if ext:
        for a, b in ((p, p2), (q, q2)):
            (ax, ay), (bx, by) = P(a), P(b)
            A(f'<line x1="{ax:.1f}" y1="{ay:.1f}" x2="{bx:.1f}" y2="{by:.1f}" stroke="#999" stroke-width="0.8"/>')
    col = TAG[tag]
    A(f'<line x1="{x1:.1f}" y1="{y1:.1f}" x2="{x2:.1f}" y2="{y2:.1f}" stroke="{col}" stroke-width="1.4" marker-start="url(#a{tag})" marker-end="url(#a{tag})"/>')
    vertical = abs(x1 - x2) < 1
    mx, my = (x1 + x2) / 2, (y1 + y2) / 2
    if vertical:
        A(f'<text x="{mx-6:.1f}" y="{my:.1f}" fill="{col}" text-anchor="middle" font-size="14" transform="rotate(-90 {mx-6:.1f} {my:.1f})">{label} {tag}</text>')
    else:
        A(f'<text x="{mx:.1f}" y="{my-5:.1f}" fill="{col}" text-anchor="middle" font-size="14">{label} {tag}</text>')

A('<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 1200 1200" font-family="system-ui,sans-serif" font-size="14">')
A('<rect width="1200" height="1200" fill="#fff"/><defs>')
for k, c in TAG.items():
    A(f'<marker id="a{k}" viewBox="0 0 10 10" refX="5" refY="5" markerWidth="7" markerHeight="7" orient="auto-start-reverse"><path d="M0,0 L10,5 L0,10 z" fill="{c}"/></marker>')
A('</defs>')
A('<text x="20" y="32" font-size="20" font-weight="bold">Chassis, top view, as I read it (oriented like photo 093648) — for review</text>')
A('<text x="20" y="54" fill="#444">Dimensions in mm. <tspan fill="#0a7d2c">M</tspan> = you measured, <tspan fill="#1f4fd8">V</tspan> = vendor CAD, <tspan fill="#c00">G</tspan> = my guess from the photos.</text>')

# centre lines
A(f'<line x1="{P((0, 230))[0]:.1f}" y1="{P((0, 230))[1]:.1f}" x2="{P((0, -230))[0]:.1f}" y2="{P((0, -230))[1]:.1f}" stroke="#bbb" stroke-dasharray="12 4 2 4"/>')
# wheels (G), behind everything
for sx in (-1, 1):
    for sy in (-1, 1):
        wdir = place((math.cos(math.radians(135)), math.sin(math.radians(135))), sx, sy)
        b = (sx * bend_x, sy * arm_y); u = (wdir[0] - b[0], wdir[1] - b[1])
        c = (b[0] + u[0] * (ARM + 20 + 8 + 19), b[1] + u[1] * (ARM + 20 + 8 + 19)); n = (-u[1], u[0])
        pts = [(c[0] + u[0] * a + n[0] * s, c[1] + u[1] * a + n[1] * s) for a, s in ((-19, -48), (19, -48), (19, 48), (-19, 48))]
        poly(pts, fill="#eee", stroke="#888", stroke_dasharray="4 3")
        text(c, "wheel G", dy=5, fill="#888", font_size="12")
# channels (V), open side outward
for sx in (-1, 1):
    rect(sx * cx - ch_w / 2, -y_end, sx * cx + ch_w / 2, y_end, fill="#e3e7ea", stroke="#333", stroke_width="1.6")
    text((sx * cx, -40), "1120 U-channel", fill="#333", font_size="13")
    text((sx * cx, -40), "open side out", dy=16, fill="#666", font_size="12")
# bent plates (top ones; bottom ones are the same outline underneath)
for sx in (-1, 1):
    for sy in (-1, 1):
        poly([place(p, sx, sy) for p in outline], fill="#cfdcea", fill_opacity="0.85", stroke="#24527a", stroke_width="1.6")
        for i, h in enumerate([(0, 0), (ARM, 0)]):
            circ(place(h, sx, sy), 7, fill="#fff", stroke="#24527a", stroke_width="1.2")
        wh = place((ARM * math.cos(math.radians(135)), ARM * math.sin(math.radians(135))), sx, sy)
        circ(wh, 7, fill="#fff", stroke="#24527a", stroke_width="1.2")
# flat (V) on top at the closed end
rect(-flat_len / 2, flat_y0, flat_len / 2, y_end, fill="#e8d6b4", fill_opacity="0.9", stroke="#6b5326", stroke_width="1.8")
text((0, flat_y0 + flat_w / 2), "1123 flat 240 × 43, on top (closed end of the U)", dy=5, fill="#6b5326", font_size="13")
# sockets (dashed)
for sx in (-1, 1):
    for sy in (-1, 1):
        x0 = sx * hole_x; x1 = sx * (hole_x + collar)
        rect(min(x0, x1), sy * arm_y - collar / 2, max(x0, x1), sy * arm_y + collar / 2, fill="none", stroke="#1d6b26", stroke_width="2", stroke_dasharray="6 3")
        circ((sx * beam_x, sy * arm_y), 1.5, fill="#1d6b26")
text((0, -y_end - 22), "open end of the U", fill="#444")

# dimensions
dim((-outer / 2, -y_end), (outer / 2, -y_end), f"{outer:g} outside the channels", 'M', off=(0, -40))
dim((-cx, -y_end), (cx, -y_end), f"{2*cx:g} channel centres", 'G', off=(0, -62))
dim((cx - ch_w / 2, 60), (cx + ch_w / 2, 60), f"{ch_w}", 'V', off=(0, 0), ext=False)
dim((-cx + ch_w / 2, -y_end), (-cx + ch_w / 2, y_end), f"{ch_len} channel", "V", off=(28, 0))
dim((-flat_len / 2, y_end), (flat_len / 2, y_end), f"{flat_len} flat = Ø14-hole lines", 'V', off=(0, 30))
dim((flat_len / 2, flat_y0), (flat_len / 2, y_end), f"{flat_w}", 'V', off=(12, 0))
dim((-bend_x, arm_y), (bend_x, arm_y), f"{2*bend_x:.1f} bend holes", 'V', off=(0, 95))
dim((-beam_x, arm_y), (beam_x, arm_y), f"{2*beam_x:.1f} beam centres", 'V', off=(0, 72))
dim((beam_x, -arm_y), (beam_x, arm_y), f"{2*arm_y:.0f} beam centres", 'G', off=(80, 0))
dim((bend_x, arm_y), (bend_x, y_end), f"{y_end-arm_y:g}", 'G', off=(115, 0))
# notes
notes = [
 "How I read it:",
 "• The chassis is a U: two 1120 channels front to back, the 1123 flat across the top end only; the bottom end is open.",
 "• The bent plates' inner arms run ACROSS the robot (along the flat), wheel arms out at 45° to the four corners.",
 "• At the closed end the inner arm lies on the channel's top flange, under the flat; the flat's end crosses the Ø14 hole.",
 "• Sockets (green dashed) stand on the bent plate from that line outward, beam centred on the inner arm.",
 "Guesses to check: the flat is flush with the channel ends; the inner arms are centred under the flat (122.5 from the middle);",
 "the open end is a mirror of the closed end (same bent-plate position, no flat); wheels are stand-ins (96 Ø).",
]
for i, t in enumerate(notes):
    A(f'<text x="20" y="{1030 + i * 21}" fill="#222" font-weight="{"bold" if i == 0 else "normal"}">{t}</text>')
A('</svg>')
print("\n".join(o))
