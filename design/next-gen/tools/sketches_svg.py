#!/usr/bin/env python3
"""First concept sketches for the next-gen robot (2026-11-30).

    python3 tools/sketches_svg.py        # writes sketches/*.png (and sketches/svg/*.svg)

The PNGs are made with macOS qlmanage and sips. Eric reads the PNGs; VS Code
does not show an SVG when it is clicked.

Sketches, not drawings: every size here is a round number or a guess, listed
in SIZES below. Nothing is measured.
"""
import re
import subprocess
import tempfile
from pathlib import Path

OUT = Path(__file__).resolve().parent.parent / "sketches"

# All in mm. GUESS = our round number; LISTING = retail listing, unchecked.
SIZES = dict(
    base_len=350, base_wid=280, base_top=120, base_bottom=25,   # GUESS
    wheel_d=96, wheel_w=30, corner_in=42,                       # GUESS (wheel centre in from each side)
    motor=(80, 36),                                             # GUESS (length, diameter)
    rack_w=280, rack_d=200, rack_h=274,                         # LISTING (RackMate T0)
    unit=44.45, units=4,
    pack=(113, 75, 62),                                         # LISTING (BL1850B): slide length, width, height
    pack_mount=15,                                              # GUESS: adapter plate under the pack
    lidar=(56, 41), lidar_plane=29.8, lidar_stand=16,           # C1 datasheet; stand GUESS
)

INK, SOFT, BLUE, RED, GREEN, FILL = "#1f2933", "#6b7785", "#1c64b0", "#b3261e", "#1e7d45", "#eef2f6"
FONT = 'font-family="Helvetica, Arial, sans-serif"'


class Svg:
    def __init__(self, w, h, title, sub):
        self.w, self.h, self.p = w, h, []
        self.p.append(f'<rect width="{w}" height="{h}" fill="white"/>')
        self.text(24, 34, title, size=20, weight="bold")
        self.text(24, 56, sub, size=12, fill=SOFT)

    def text(self, x, y, s, size=12, fill=INK, anchor="start", weight="normal"):
        for i, line in enumerate(s.split("\n")):
            line = line.replace("&", "&amp;").replace("<", "&lt;")
            self.p.append(f'<text x="{x:.1f}" y="{y + i * size * 1.25:.1f}" font-size="{size}" fill="{fill}" '
                          f'text-anchor="{anchor}" font-weight="{weight}" {FONT}>{line}</text>')

    def rect(self, x, y, w, h, fill=FILL, stroke=INK, sw=1.5, dash=None, rx=0, op=1):
        d = f' stroke-dasharray="{dash}"' if dash else ""
        self.p.append(f'<rect x="{x:.1f}" y="{y:.1f}" width="{w:.1f}" height="{h:.1f}" rx="{rx}" fill="{fill}" '
                      f'fill-opacity="{op}" stroke="{stroke}" stroke-width="{sw}"{d}/>')

    def line(self, x1, y1, x2, y2, stroke=INK, sw=1.5, dash=None, arrow=False):
        d = f' stroke-dasharray="{dash}"' if dash else ""
        a = f' marker-end="url(#a{stroke[1:]})"' if arrow else ""
        if arrow and stroke not in self.p[0]:
            self.p.insert(0, f'<defs><marker id="a{stroke[1:]}" viewBox="0 0 10 10" refX="9" refY="5" markerWidth="7" '
                             f'markerHeight="7" orient="auto"><path d="M0,0 L10,5 L0,10 z" fill="{stroke}"/></marker></defs>')
        self.p.append(f'<line x1="{x1:.1f}" y1="{y1:.1f}" x2="{x2:.1f}" y2="{y2:.1f}" stroke="{stroke}" '
                      f'stroke-width="{sw}"{d}{a}/>')

    def circle(self, x, y, r, fill="white", stroke=INK, sw=1.5):
        self.p.append(f'<circle cx="{x:.1f}" cy="{y:.1f}" r="{r:.1f}" fill="{fill}" stroke="{stroke}" stroke-width="{sw}"/>')

    def box(self, x, y, w, h, label, fill=FILL, stroke=INK, size=12):
        self.rect(x, y, w, h, fill=fill, stroke=stroke, rx=5)
        n = label.count("\n") + 1
        self.text(x + w / 2, y + h / 2 - (n - 1) * size * 0.625 + size * 0.35, label, size=size, anchor="middle")

    def poly(self, pts, fill=FILL, stroke=INK, sw=1.5, dash=None):
        d = f' stroke-dasharray="{dash}"' if dash else ""
        self.p.append(f'<polygon points="{" ".join(f"{x:.1f},{y:.1f}" for x, y in pts)}" fill="{fill}" '
                      f'stroke="{stroke}" stroke-width="{sw}"{d}/>')

    def rrect(self, cx, cy, w, h, deg, fill=FILL, stroke=INK, sw=1.5, rx=0):
        """Rectangle w x h centred on (cx, cy), turned deg."""
        self.p.append(f'<rect x="{-w / 2:.1f}" y="{-h / 2:.1f}" width="{w:.1f}" height="{h:.1f}" rx="{rx}" fill="{fill}" '
                      f'stroke="{stroke}" stroke-width="{sw}" transform="translate({cx:.1f},{cy:.1f}) rotate({deg})"/>')

    def ellipse(self, x, y, rx, ry, fill="white", stroke=INK, sw=1.5):
        self.p.append(f'<ellipse cx="{x:.1f}" cy="{y:.1f}" rx="{rx:.1f}" ry="{ry:.1f}" fill="{fill}" stroke="{stroke}" '
                      f'stroke-width="{sw}"/>')

    def save(self, name, px=1800):
        body = "\n".join(self.p)
        (OUT / "svg").mkdir(parents=True, exist_ok=True)
        (OUT / "svg" / f"{name}.svg").write_text(
            f'<svg xmlns="http://www.w3.org/2000/svg" width="{self.w}" height="{self.h}" '
            f'viewBox="0 0 {self.w} {self.h}">\n{body}\n</svg>\n')
        # qlmanage only makes square thumbnails: render centred on a square canvas, then crop
        # (sips -c crops about the centre).
        m = max(self.w, self.h)
        with tempfile.TemporaryDirectory() as t:
            sq = Path(t) / f"{name}.svg"
            sq.write_text(f'<svg xmlns="http://www.w3.org/2000/svg" width="{m}" height="{m}" viewBox="0 0 {m} {m}">'
                          f'<rect width="{m}" height="{m}" fill="white"/>\n'
                          f'<g transform="translate({(m - self.w) / 2},{(m - self.h) / 2})">{body}</g>\n</svg>\n')
            subprocess.run(["qlmanage", "-t", "-s", str(px), "-o", t, str(sq)], check=True, capture_output=True)
            png = OUT / f"{name}.png"
            png.write_bytes(Path(t, f"{name}.svg.png").read_bytes())
        subprocess.run(["sips", "-c", str(round(px * self.h / m)), str(round(px * self.w / m)), str(png)],
                       check=True, capture_output=True)
        print("wrote", png)


def power():
    s = Svg(1240, 690, "Sketch 1: power (v3)", "Two 18 V packs side by side onto one bus (not in series: see the note). "
            "Pull either pack: motors stop, computers stay up. No part is chosen.")
    s.rect(16, 76, 950, 598, fill="none", stroke=SOFT, dash="7 5", rx=10)
    s.text(30, 98, "BASE", size=13, fill=SOFT, weight="bold")
    s.rect(980, 76, 244, 598, fill="none", stroke=SOFT, dash="7 5", rx=10)
    s.text(994, 98, "TOWER (4U rack)", size=13, fill=SOFT, weight="bold")

    for i, y in enumerate((150, 290)):
        n = "AB"[i]
        s.box(36, y, 130, 70, f"Makita pack {n}\n18 V (15 to 21 V)")
        s.line(166, y + 35, 196, y + 35, arrow=True)
        s.box(198, y, 130, 70, "Fuse +\nideal diode")
        s.line(328, y + 35, 370, y + 35)
        s.text(101, y + 88, f"bay switch {n}", size=11, fill=RED, anchor="middle")
    s.line(370, 185, 370, 325, sw=3)
    s.line(370, 255, 398, 255, arrow=True)
    s.box(400, 215, 130, 80, "Main switch +\nlow-voltage\ncut-off")
    s.line(530, 255, 572, 255, sw=3)
    s.line(572, 150, 572, 325, sw=3)
    s.text(564, 132, "pack bus\n15 to 21 V", size=11, fill=SOFT, anchor="end")

    # motors: raw pack voltage
    s.line(572, 150, 608, 150, arrow=True)
    s.box(610, 115, 110, 70, "Motor-enable\nrelay", stroke=RED, fill="#fdeeee")
    s.line(720, 150, 738, 150, arrow=True)
    s.box(740, 115, 120, 70, "2 motor controllers\n(RoboClaw kind,\n2 motors each)")
    s.line(860, 150, 878, 150, arrow=True)
    s.box(880, 115, 76, 70, "4 motors\n+ encoders")
    s.text(610, 204, "Raw pack voltage to the controllers. Relay closes only when:\nboth bay switches made, e-stop not pressed, microcontroller says go.",
           size=11, fill=RED)

    # the one 12 V converter
    s.line(572, 325, 608, 325, arrow=True)
    s.box(610, 290, 110, 70, "12 V converter\n(the only one)\nabout 15 A")
    s.line(720, 325, 908, 325, arrow=True)
    s.text(855, 316, "12 V rail", size=11, fill=SOFT, anchor="middle")
    s.box(910, 290, 130, 70, "TOWER POWER\nconnector, 12 V", stroke=BLUE, fill="#e8f1fb")
    s.line(1040, 325, 1058, 325, arrow=True)
    s.box(1060, 290, 150, 70, "Riser up one post:\na fused tap per shelf")
    s.line(1135, 360, 1135, 398, arrow=True)
    s.box(1060, 400, 150, 70, "5 V made on the shelf,\nbeside the computer\nthat uses it")
    s.text(1060, 190, "Computers that take 12 V\nplug straight into a tap.", size=11, fill=SOFT)

    # base electronics from the 12 V rail
    s.line(770, 325, 770, 508, arrow=True)
    s.box(700, 510, 140, 70, "5 V converter (base)\nabout 5 A")
    s.line(700, 545, 548, 545, arrow=True)
    s.box(396, 510, 150, 70, "Base Raspberry Pi\n(the programmable one)")
    s.line(396, 545, 368, 545, stroke=BLUE, dash="5 4", arrow=True)
    s.text(381, 600, "USB: data and 5 V", size=11, fill=BLUE, anchor="middle")
    s.box(206, 510, 160, 70, "Real-time micro\n(Teensy 4 kind)\nUSB device")
    s.box(36, 510, 142, 70, "Optical flow sensor,\ndead wheel encoders")
    s.line(178, 545, 204, 545, arrow=True)
    s.line(286, 510, 286, 480, stroke=BLUE, dash="5 4")
    s.line(286, 480, 800, 480, stroke=BLUE, dash="5 4")
    s.line(800, 480, 800, 187, stroke=BLUE, dash="5 4", arrow=True)
    s.text(440, 472, "serial to the motor controllers", size=11, fill=BLUE)
    s.line(471, 580, 471, 635, stroke=BLUE, dash="5 4")
    s.line(471, 635, 975, 635, stroke=BLUE, dash="5 4")
    s.line(975, 635, 975, 573, stroke=BLUE, dash="5 4", arrow=True)
    s.text(600, 628, "Ethernet", size=11, fill=BLUE)
    s.box(910, 500, 130, 70, "TOWER DATA\nconnector: Ethernet", stroke=BLUE, fill="#e8f1fb")
    s.line(1040, 535, 1100, 535, stroke=BLUE, dash="5 4", arrow=True)
    s.text(1060, 560, "To the tower's switch.\nCommands in; odometry\nand battery state out.", size=11, fill=BLUE)

    s.text(36, 400, "NOT IN SERIES. Two 18 V packs in series are\n30 to 42 V. A RoboClaw's limit is 34 V, and\npulling one pack would cut everything.\nTo be confirmed with Eric.", size=12, fill=RED)
    s.text(36, 650, "Blue = base / tower contract and data.  Red = what stops the motors.", size=11, fill=SOFT)
    s.save("1_power")


def side():
    z = SIZES
    k, x0, y0 = 1.3, 250, 690
    X = lambda mm: x0 + k * mm
    Y = lambda mm: y0 - k * mm
    s = Svg(1080, 760, "Sketch 2: side view (v4)", "Front is to the left. X-drive: the wheels sit at 45 degrees, so they "
            "look narrow from the side. Sizes are round guesses; nothing is measured.")
    L, top, rh = z["base_len"], z["base_top"], z["rack_h"]
    s.line(X(-90), Y(0), X(L + 90), Y(0), stroke=SOFT)
    s.rect(X(0), Y(top), k * L, k * (top - z["base_bottom"]), rx=4)
    r, c = z["wheel_d"] / 2, z["corner_in"]
    for ax in (c, L - c):
        s.ellipse(X(ax), Y(r), k * (r * 0.707 + 10), k * r, fill="#d5dbe2")
        s.circle(X(ax), Y(r), 4, fill=INK)
    # battery, on the side between the wheels
    _, pw, ph = z["pack"]
    zb, pm = z["base_bottom"], z["pack_mount"]
    s.rect(X(L / 2 - pw / 2 - 4), Y(zb + pm), k * (pw + 8), k * pm, fill="#9aa5b1", stroke=INK)
    s.rect(X(L / 2 - pw / 2), Y(zb + pm + ph), k * pw, k * ph, fill="#dcefe2", stroke=GREEN)
    s.text(X(L / 2), Y(zb + pm + ph / 2 + 6) + 4, "pack, upside\ndown, end on", size=11, fill=GREEN, anchor="middle")
    # rack, centred
    rx0 = (L - z["rack_d"]) / 2
    s.rect(X(rx0), Y(top + rh), k * z["rack_d"], k * rh, fill="white")
    for px in (rx0, rx0 + z["rack_d"] - 14):
        s.rect(X(px), Y(top + rh), k * 14, k * rh, fill="#c9d1da")
    u0 = top + (rh - z["unit"] * z["units"]) / 2
    for i in (0, 1, 3, 4):
        s.line(X(rx0 + 14), Y(u0 + i * z["unit"]), X(rx0 + z["rack_d"] - 14), Y(u0 + i * z["unit"]), stroke=SOFT, sw=1)
    for a, n, lab in [(0, 1, "1U  mini PC"), (1, 2, "2U  Jetson"), (3, 1, "1U  Raspberry Pis")]:
        s.text(X(rx0 + z["rack_d"] / 2), Y(u0 + (a + n / 2) * z["unit"]) + 4, lab, size=11, anchor="middle")
    lw, lh = z["lidar"]
    cx, zt = rx0 + z["rack_d"] / 2, top + rh
    s.rect(X(cx - 18), Y(zt + z["lidar_stand"]), k * 36, k * z["lidar_stand"], fill="#c9d1da")
    s.rect(X(cx - lw / 2), Y(zt + z["lidar_stand"] + lh), k * lw, k * lh, fill="#fbe9d0", stroke="#b26a00")
    zp = zt + z["lidar_stand"] + z["lidar_plane"]
    s.line(X(-80), Y(zp), X(L + 80), Y(zp), stroke="#b26a00", sw=1, dash="8 4")
    s.text(X(L + 84), Y(zp) + 4, "lidar scan plane,\nabove everything", size=11, fill="#b26a00")
    s.rect(X(rx0 - 26), Y(top + 200), k * 26, k * 22, fill="#e8f1fb", stroke=BLUE)
    s.text(X(rx0 - 32), Y(top + 189) + 4, "cameras", size=11, fill=BLUE, anchor="end")
    s.line(X(-80), Y(top), X(L + 80), Y(top), stroke=BLUE, sw=2, dash="10 4")
    s.text(X(L + 84), Y(top) - 6, "INTERFACE PLANE\nbolt pattern, 12 V connector,\nEthernet connector", size=11, fill=BLUE)
    s.text(X(L + 84), Y(78), "BASE: 2 packs, 4 motors, 2 motor\ncontrollers, 12 V and 5 V converters,\nreal-time micro + Raspberry Pi,\nodometry sensors",
           size=11)
    s.text(X(L + 84), Y(top + 150), "TOWER: bought 10-inch 4U rack\n(RackMate T0 size: 280 wide,\n200 deep, 274 tall)", size=11)
    s.text(X(c), Y(-16), "rocking pair", size=11, fill=RED, anchor="middle")
    s.text(X(L - c), Y(-16), "fixed pair", size=11, anchor="middle")
    s.text(X(L / 2), Y(-16), "packs slide out sideways;\ngrey: mount on the base floor", size=11, fill=GREEN, anchor="middle")
    s.text(X(40), Y(top + rh - 20), "FRONT", size=12, fill=SOFT, weight="bold", anchor="end")
    s.line(X(-2), Y(top + rh - 17), X(-45), Y(top + rh - 17), stroke=SOFT, arrow=True)

    def vdim(xmm, a, b, label):
        s.line(X(xmm), Y(a), X(xmm), Y(b), stroke=SOFT, sw=1)
        for q in (a, b):
            s.line(X(xmm) - 5, Y(q), X(xmm) + 5, Y(q), stroke=SOFT, sw=1)
        s.text(X(xmm) - 8, Y((a + b) / 2) + 4, label, size=11, fill=SOFT, anchor="end")
    total = zt + z["lidar_stand"] + lh
    vdim(-60, 0, top, f"base {top}")
    vdim(-60, top, zt, f"rack {rh}")
    vdim(-60, zt, total, f"lidar {total - zt:.0f}")
    vdim(-130, 0, total, f"about {round(total, -1):.0f}\n(18 in = 457)")
    s.line(X(0), Y(-40), X(L), Y(-40), stroke=SOFT, sw=1)
    s.text(X(L / 2), Y(-40) + 15, f"about {L} long", size=11, fill=SOFT, anchor="middle")
    s.save("2_side")


def top():
    z = SIZES
    k, x0, y0 = 1.7, 90, 130
    X = lambda mm: x0 + k * mm
    Y = lambda mm: y0 + k * mm
    P = lambda pts: [(X(a), Y(b)) for a, b in pts]
    L, W, c = z["base_len"], z["base_wid"], z["corner_in"]
    s = Svg(1210, 760, "Sketch 3: base from above (v4, X-drive)", "Front is to the left. Seen with the top deck off. "
            "Sizes are round guesses; nothing is measured.")
    s.rect(X(0), Y(0), k * L, k * W, fill="none", stroke=SOFT, sw=1, dash="3 4")
    chev = [(30, 5), (140, 115), (140, 165), (30, 275), (30, 225), (90, 165), (90, 115), (30, 55)]
    # fixed frame: rear arms, spine, battery pods
    s.poly(P([(L - a, b) for a, b in chev]))
    pl, pw, ph = z["pack"]
    px = L / 2 - pw / 2
    for yy in (0, W - pl - 4):
        s.rect(X(px - 4), Y(yy), k * (pw + 8), k * (pl + 4))
    s.rect(X(140), Y(118), k * (L - 280), k * 44, stroke="none")
    # rocking frame: front arms
    s.poly(P(chev), fill="#fdeeee", stroke=RED)
    s.circle(X(140), Y(W / 2), 7, fill=RED, stroke=RED)
    s.line(X(-30), Y(W / 2), X(L + 30), Y(W / 2), stroke=SOFT, sw=1, dash="14 4 3 4")
    for yy in (81, W - 93):
        s.rect(X(px - 16), Y(yy), k * 12, k * 12, fill=INK)
    # wheels and motors
    ml, md = z["motor"]
    for wx, sx in ((c, 1), (L - c, -1)):
        for wy, sy in ((c, 1), (W - c, -1)):
            deg = 45 * sx * sy
            off = (z["wheel_w"] / 2 + 6 + ml / 2) * 0.7071
            s.rrect(X(wx + sx * off), Y(wy + sy * off), k * ml, k * md, deg, fill="white", stroke=SOFT, rx=4)
            s.rrect(X(wx), Y(wy), k * z["wheel_w"], k * z["wheel_d"], deg, fill="#d5dbe2", rx=6)
    # packs
    for i, yy in enumerate((0, W - pl)):
        s.rect(X(px), Y(yy), k * pw, k * pl, fill="#dcefe2", stroke=GREEN)
        s.rect(X(px + 12), Y(0 if i == 0 else W - 8), k * (pw - 24), k * 8, fill=GREEN, stroke=GREEN)
        s.text(X(px + pw / 2), Y(yy + pl / 2) + 4, f"pack {'AB'[i]}", size=12, fill=GREEN, anchor="middle")
        s.text(X(px + pw / 2), Y(22 if i == 0 else W - 18) + 4, "latch", size=10, fill=GREEN, anchor="middle")
        ya, yb = (Y(-4), Y(-30)) if i == 0 else (Y(W + 4), Y(W + 30))
        s.line(X(px + pw / 2), ya, X(px + pw / 2), yb, stroke=GREEN, arrow=True)
    # rear electronics bay
    s.poly(P([(L - 46, 108), (L - 3, 94), (L - 3, 186), (L - 46, 172)]), fill="white", stroke=SOFT, dash="5 3")
    s.text(X(L - 24), Y(W / 2 - 12), "12 V\nconv.,\nfuses", size=11, fill=SOFT, anchor="middle")
    # tower connectors
    s.rect(X(L / 2 - 8), Y(W / 2 - 20), k * 16, k * 12, fill="#e8f1fb", stroke=BLUE)
    s.rect(X(L / 2 - 8), Y(W / 2 + 8), k * 16, k * 12, fill="#e8f1fb", stroke=BLUE)
    # rack footprint
    rx0 = (L - z["rack_d"]) / 2
    s.rect(X(rx0), Y(0), k * z["rack_d"], k * z["rack_w"], fill="none", stroke=BLUE, sw=2, dash="10 4")
    for bx in (rx0 + 10, rx0 + z["rack_d"] - 10):
        for by in (10, W - 10):
            s.circle(X(bx), Y(by), 5, fill="white", stroke=BLUE, sw=2)

    cx = X(L) + 75
    notes = [
        (RED, "Rocking frame: both front wheels and their\nmotors on one V-shaped frame, on a pin (red\ndot) along the centre line. Three-point\nsupport, so all four wheels stay loaded.\nMotor cables need a little slack here."),
        (INK, "Rubber bumpers on the fixed frame, about\n6 mm of travel at the wheel."),
        (GREEN, "One pack each side, end on: it slides in\ntoward the centre, upside down, onto a\nmount on the base floor. Latch outside.\nThis only fits between the motors because\nthe base is now 350 long and the motors\nare guessed at 80 long. A switch in each\nbay drops motor-enable."),
        (BLUE, "Dashed: rack footprint, 280 x 200, centred.\nCircles: tower bolts (positions not chosen).\nSmall boxes: 12 V and Ethernet connectors up\nthrough the deck."),
        (SOFT, "White boxes: motors (size guessed). They\nfill the floor of the base. The only free\nfloor is the small bay at the back, so the\nmotor controllers, the micro and the base\nPi go on a tray above the motors, under\nthe deck (not drawn)."),
    ]
    yy = Y(0) + 8
    for col, t in notes:
        s.rect(cx, yy - 10, 10, 10, fill=col, stroke=col)
        s.text(cx + 18, yy, t, size=11.5)
        yy += (t.count("\n") + 1) * 14.5 + 20
    s.text(X(c), Y(W) + 26, "rocking pair", size=11, fill=RED, anchor="middle")
    s.text(X(L - c), Y(W) + 26, "fixed pair", size=11, anchor="middle")
    s.text(X(36), Y(W) + 66, "FRONT", size=12, fill=SOFT, weight="bold")
    s.line(X(30), Y(W) + 62, X(-15), Y(W) + 62, stroke=SOFT, arrow=True)
    s.text(X(L / 2), Y(W) + 66, f"about {L} long x {W} wide", size=11, fill=SOFT, anchor="middle")
    s.save("3_base_top")


def pinwheel():
    """Eric's question (2026-11-30): a square with one wheel per side, pinwheel fashion."""
    z = SIZES
    S, inset, ml, md, ww, wd = 300, 52, 100, 36, z["wheel_w"], z["wheel_d"]   # GUESS: square size, motor 100 long
    k, x0, y0 = 1.7, 110, 120
    X = lambda mm: x0 + k * mm
    Y = lambda mm: y0 + k * mm
    s = Svg(1210, 760, "Sketch 4: pinwheel base (Eric's question)", "A 300 square, one omni wheel per side, each motor "
            "lying along its side. Sizes are round guesses; nothing is measured.")
    s.rect(X(0), Y(0), k * S, k * S, fill=FILL, rx=4)
    s.rect(X(70), Y(70), k * 160, k * 160, fill="white", stroke=SOFT, dash="5 3")
    s.text(X(150), Y(86), "free floor, 160 x 160", size=11, fill=SOFT, anchor="middle")
    pl, pw, _ = z["pack"]
    for i, yy in enumerate((150 - pw - 2, 152)):
        s.rect(X(150 - pl / 2), Y(yy), k * pl, k * pw, fill="#dcefe2", stroke=GREEN)
        s.text(X(150), Y(yy + pw / 2) + 4, f"pack {'AB'[i]}", size=12, fill=GREEN, anchor="middle")
    s.circle(X(150), Y(150), 4, fill=INK)

    def unit(turn):
        # one wheel + motor, drawn for the top side, then turned about the centre
        g = f'<g transform="rotate({turn} {X(150):.1f} {Y(150):.1f})">'
        s.p.append(g)
        s.rect(X(61), Y(inset - md / 2), k * ml, k * md, fill="white", stroke=SOFT, rx=4)
        s.rect(X(40 - ww / 2), Y(inset - wd / 2), k * ww, k * wd, fill="#d5dbe2", rx=6)
        s.line(X(12), Y(inset + 30), X(12), Y(inset - 30), stroke=RED, sw=2, arrow=True)
        s.line(X(12), Y(inset - 30), X(12), Y(inset + 30), stroke=RED, sw=2, arrow=True)
        s.p.append("</g>")
    for t in (0, 90, 180, 270):
        unit(t)
    # gap marker on the top side
    s.line(X(161), Y(-10), X(200), Y(-10), stroke=BLUE, sw=2)
    s.text(X(180), Y(-16), "gap 39", size=11, fill=BLUE, anchor="middle")

    cx = X(S) + 70
    notes = [
        (INK, "Yes, it drives. It is an X-drive turned 45 degrees:\ntwo wheels push forward and back, two push\nsideways, and omni rollers let the others slide."),
        (RED, "Red arrows: the way each wheel pushes. It turns\nonly because each wheel is off to one end of its\nside. With the wheels at the middle of the sides,\nevery push would aim at the centre and the\nrobot could not turn at all."),
        (SOFT, "Against the X layout: straight ahead it has the\nwheel's own speed (the X has 1.4 times that)\nand the push of two wheels, not four at an angle.\nDiagonally it is the other way round."),
        (GREEN, "Gain: the motors move to the edges, so the middle\nof the floor is free. Both packs fit there, and so\nwould the controllers."),
        (BLUE, "Cost: the wheels and motors now wall in every\nside. The opening left on a side is 39 here, and\na pack needs about 83 to slide through. That\ntakes a 350 square (with 100 long motors), or\npacks loaded from below or above."),
    ]
    yy = Y(0) + 8
    for col, t in notes:
        s.rect(cx, yy - 10, 10, 10, fill=col, stroke=col)
        s.text(cx + 18, yy, t, size=11.5)
        yy += (t.count("\n") + 1) * 14.5 + 20
    s.save("4_pinwheel")


if __name__ == "__main__":
    power()
    side()
    top()
    pinwheel()
