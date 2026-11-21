"""Plan view of the beam socket (left front corner) in the ROBOT frame (front up the page,
right to the right), with lettered dimensions to measure.
Model coordinates are the channel frame; R maps them to the robot: web (+Y) = robot left.
Numbers mirror the /* [Guessed] */ block of parts/beam_socket/beam_socket.scad.
Usage: python3 tools/socket_plan_svg.py > scratch/beam_socket/plan.svg"""
import math
outer, tab_angle, tab_w, tab_len, screw_dist, screw_pitch = 40.6, 45, 48, 100, 92, 32
S = 3.3                       # px per mm
ox, oy = 640, 500             # socket centre in px
def R(x, y): return (-y, x)        # channel -> robot (rotate +90)
def P(x, y):
    X, Y = R(x, y); return (ox + X*S, oy - Y*S)
def pts(ps): return " ".join(f"{a:.1f},{b:.1f}" for a, b in (P(*p) for p in ps))
c, s = math.cos(math.radians(tab_angle)), math.sin(math.radians(tab_angle))
def arm(u, v): return (u*c - v*s, u*s + v*c)      # along-arm (u) / across-arm (v) -> plan
tab = [arm(0, -tab_w/2), arm(tab_len, -tab_w/2), arm(tab_len, tab_w/2), arm(0, tab_w/2)]
o = outer/2
sq = [(-o, -o), (o, -o), (o, o), (-o, o)]
screws = [arm(screw_dist, -screw_pitch/2), arm(screw_dist, screw_pitch/2)]
out = []
A = out.append
A('<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 1000 800" font-family="system-ui,sans-serif" font-size="15">')
A('<rect width="1000" height="800" fill="#fff"/>')
A('<defs><marker id="ar" viewBox="0 0 10 10" refX="5" refY="5" markerWidth="7" markerHeight="7" orient="auto-start-reverse"><path d="M0,0 L10,5 L0,10 z" fill="#c00"/></marker></defs>')
A(f'<polygon points="{pts(tab)}" fill="#bff0bf" stroke="#2a2" stroke-width="2"/>')
A(f'<polygon points="{pts(sq)}" fill="#7fdc7f" stroke="#171" stroke-width="2"/>')
# channel U inside the collar (web at +Y)
ch = 16
A(f'<polyline points="{pts([(-ch,-ch),(-ch,ch),(ch,ch),(ch,-ch)])}" fill="none" stroke="#555" stroke-width="5"/>')
for x, y in screws:
    cx, cy = P(x, y); A(f'<circle cx="{cx:.1f}" cy="{cy:.1f}" r="{4.4/2*S:.1f}" fill="#fff" stroke="#000" stroke-width="2"/>')
# centre line of the arm
a0, a1 = P(0, 0), P(*arm(tab_len + 15, 0))
A(f'<line x1="{a0[0]}" y1="{a0[1]}" x2="{a1[0]:.1f}" y2="{a1[1]:.1f}" stroke="#888" stroke-dasharray="8 5"/>')
def dim(p, q, label, off=0):
    (x1, y1), (x2, y2) = P(*p), P(*q)
    A(f'<line x1="{x1:.1f}" y1="{y1:.1f}" x2="{x2:.1f}" y2="{y2:.1f}" stroke="#c00" stroke-width="1.8" marker-start="url(#ar)" marker-end="url(#ar)"/>')
    mx, my = (x1+x2)/2, (y1+y2)/2
    A(f'<circle cx="{mx:.1f}" cy="{my:.1f}" r="13" fill="#c00"/><text x="{mx:.1f}" y="{my+5:.1f}" fill="#fff" text-anchor="middle" font-weight="bold">{label}</text>')
dim(arm(0, -tab_w/2 - 10), arm(tab_len, -tab_w/2 - 10), "C")
dim(arm(0, tab_w/2 + 10), arm(screw_dist, tab_w/2 + 10), "D")
dim(arm(tab_len + 8, -tab_w/2), arm(tab_len + 8, tab_w/2), "B")
dim(screws[0], screws[1], "E")
# angle A
r = 55; a0x, a0y = P(0, r)
ex, ey = P(r*c, r*s)
A(f'<path d="M{a0x:.1f},{a0y:.1f} A{r*S:.1f},{r*S:.1f} 0 0 1 {ex:.1f},{ey:.1f}" fill="none" stroke="#c00" stroke-width="1.8"/>')
A(f'<line x1="{ox}" y1="{oy}" x2="{a0x-20:.1f}" y2="{a0y}" stroke="#888" stroke-dasharray="4 4"/>')
A(f'<text x="{a0x-25:.1f}" y="{a0y+18:.1f}" text-anchor="end" fill="#333">robot front edge</text>')
mx, my = P(r*math.cos(math.radians(67.5)), r*math.sin(math.radians(67.5)))
A(f'<circle cx="{mx:.1f}" cy="{my:.1f}" r="13" fill="#c00"/><text x="{mx:.1f}" y="{my+5:.1f}" fill="#fff" text-anchor="middle" font-weight="bold">A</text>')
# labels
lab = [(P(-o - 12, 0), "collar (beam inside)"), (P(0, ch + 12), "web"),
       (P(*arm(tab_len - 5, 0)), "arm screws"), (P(0, -o - 40), "→ open side faces the robot's middle")]
for (x, y), t in lab: A(f'<text x="{x:.1f}" y="{y:.1f}" text-anchor="middle" fill="#333">{t}</text>')
A('<text x="20" y="30" font-size="18" font-weight="bold">Beam socket, left front corner, seen from above (guessed sizes, to scale)</text>')
rows = [("A", f"angle of the arm: {abs(90 - tab_angle)}° off the robot's front edge"),
        ("B", f"width of the arm's top: {tab_w} mm"),
        ("C", f"beam centre to the end of the tab: {tab_len} mm"),
        ("D", f"beam centre to the line of the two arm screws: {screw_dist} mm"),
        ("E", f"spacing of the two arm screws: {screw_pitch} mm"),
        ("F", "height of the arm top below the chassis top the beam stands on: 0 mm (not shown, it's a height)")]
for i, (k, t) in enumerate(rows):
    A(f'<text x="20" y="{640 + i*24}"><tspan fill="#c00" font-weight="bold">{k}</tspan>  guess: {t}</text>')
A('<text x="930" y="80" text-anchor="middle" font-weight="bold" fill="#06c">FRONT</text><line x1="930" y1="150" x2="930" y2="92" stroke="#06c" stroke-width="3" marker-end="url(#ar)"/>')
A('</svg>')
print("\n".join(out))
