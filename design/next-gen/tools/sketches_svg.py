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
    base_len=457, base_wid=457,                                 # FTC R101: 18 in cube (457.2)
    base_top=120, base_bottom=25,                               # GUESS
    wheel_d=96, wheel_w=30,                                     # GUESS
    corner_in=48,                                               # wheel centre in from each side: a 96 x 30
                                                                # wheel at 45 deg then just touches the envelope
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
    s = Svg(1240, 760, "Sketch 2: side view (v5)", "Front is to the left. Wheels out at the corners of the FTC starting "
            "size, an 18 in (457) cube. Other sizes are round guesses; nothing is measured.")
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
    s.text(X(L / 2), Y(-40) + 15, f"{L} long (18 in)", size=11, fill=SOFT, anchor="middle")
    s.save("2_side")


def top():
    z = SIZES
    k, x0, y0 = 1.25, 90, 130
    X = lambda mm: x0 + k * mm
    Y = lambda mm: y0 + k * mm
    P = lambda pts: [(X(a), Y(b)) for a, b in pts]
    L, W, c = z["base_len"], z["base_wid"], z["corner_in"]
    s = Svg(1210, 830, "Sketch 3: base from above (v5, X-drive)", "Front is to the left, top deck off. Wheels out at the "
            "corners of the FTC starting size, 18 x 18 in (457 square). Other sizes are guesses.")
    s.rect(X(0), Y(0), k * L, k * W, fill="none", stroke=SOFT, sw=1, dash="3 4")
    xi, xa = 120, 170          # V frame: inner and outer face of its cross-bar
    chev = [(30, 5), (xa, xa - 25), (xa, W - xa + 25), (30, W - 5), (30, W - 55), (xi, W - xi - 25), (xi, xi + 25), (30, 55)]
    s.text(X(L), Y(-8), "FTC envelope, 457 square", size=11, fill=SOFT, anchor="end")
    # fixed frame: rear arms, spine, battery pods
    s.poly(P([(L - a, b) for a, b in chev]))
    pl, pw, ph = z["pack"]
    px = L / 2 - pw / 2
    for yy in (0, W - pl - 4):
        s.rect(X(px - 4), Y(yy), k * (pw + 8), k * (pl + 4))
    s.rect(X(xa), Y(W / 2 - 30), k * (L - 2 * xa), k * 60, stroke="none")
    # rocking frame: front arms
    s.poly(P(chev), fill="#fdeeee", stroke=RED)
    s.circle(X(xa), Y(W / 2), 7, fill=RED, stroke=RED)
    s.line(X(-30), Y(W / 2), X(L + 30), Y(W / 2), stroke=SOFT, sw=1, dash="14 4 3 4")
    for yy in (xa - 22, W - xa + 10):
        s.rect(X(xa), Y(yy), k * 12, k * 12, fill=INK)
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
    s.poly(P([(L - 115, 160), (L - 40, 105), (L - 40, W - 105), (L - 115, W - 160)]), fill="white", stroke=SOFT, dash="5 3")
    s.text(X(L - 78), Y(W / 2 - 26), "controllers,\nconverters,\nfuses, micro,\nbase Pi", size=11, fill=SOFT, anchor="middle")
    # tower connectors
    s.rect(X(L / 2 - 8), Y(W / 2 - 20), k * 16, k * 12, fill="#e8f1fb", stroke=BLUE)
    s.rect(X(L / 2 - 8), Y(W / 2 + 8), k * 16, k * 12, fill="#e8f1fb", stroke=BLUE)
    # rack footprint
    rx0 = (L - z["rack_d"]) / 2
    ry0 = (W - z["rack_w"]) / 2
    s.rect(X(rx0), Y(ry0), k * z["rack_d"], k * z["rack_w"], fill="none", stroke=BLUE, sw=2, dash="10 4")
    for bx in (rx0 + 10, rx0 + z["rack_d"] - 10):
        for by in (ry0 + 10, W - ry0 - 10):
            s.circle(X(bx), Y(by), 5, fill="white", stroke=BLUE, sw=2)

    cx = X(L) + 75
    notes = [
        (RED, "Rocking frame: both front wheels and their\nmotors on one V-shaped frame, on a pin (red\ndot) along the centre line. Three-point\nsupport, so all four wheels stay loaded.\nMotor cables need a little slack here."),
        (INK, "Rubber bumpers on the fixed frame, about\n6 mm of travel at the wheel."),
        (GREEN, "One pack each side, end on: it slides in\ntoward the centre, upside down, onto a\nmount on the base floor. Latch outside.\nThere is now room to spare beside the\nmotors, even if they are 110 long. A\nswitch in each bay drops motor-enable."),
        (BLUE, "Dashed: rack footprint, 280 x 200, centred.\nCircles: tower bolts (positions not chosen).\nSmall boxes: 12 V and Ethernet connectors up\nthrough the deck."),
        (SOFT, "White boxes: motors (80 long, a guess).\nDashed bay at the back: floor space for\nthe controllers, converters, micro and\nbase Pi. No tray above the motors is\nneeded now. The space inside the front\nV is also free."),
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
    s.text(X(L / 2), Y(W) + 66, f"{L} x {W} (18 x 18 in)", size=11, fill=SOFT, anchor="middle")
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


# Six-wheel base in folded plate (2026-11-30). MEASURED = Eric's rough measurement; SPEC = goBILDA spec sheet.
SIX = dict(
    L=457, W=457,                    # lid outside, FTC R101
    t=2.3,                           # 11 gauge aluminium, 0.0907 in (from memory, unchecked)
    fold=76,                         # Eric: 3 in folds, from 24 in pieces (3 + 18 + 3)
    wheel_d=102, wheel_w=30,         # MEASURED diameter (101 to 103); width GUESS
    ex=56,                           # end axles in from the ends
    drop=3,                          # GUESS: centre wheels lower by this
    chan=60,                         # GUESS: wheel channel, lid flange to tray wall
    clear=28,                        # GUESS: ground clearance under the tray
    deck=108,                        # underside of the lid: 3 above the end wheels
    lip=20,                          # GUESS (ours): tray wall turned in at the top, bolted to the lid
    motor=(116.5, 37.5), shaft=24,   # SPEC 5202-0002-0019: body length, diameter, shaft length
    doubler=4,                       # GUESS: thicker plate behind the motor face
    rack=(280, 200),                 # LISTING: 10-inch rack, width and depth
)
LID, TRAY, TRAYFILL, OMNI, OFILL, TFILL = INK, "#6b3fa0", "#f3eefa", "#b26a00", "#fbe9d0", "#8d99a6"


def six_wheel():
    """Six wheels, traction centre, omni corners: from above and from the side (v2)."""
    z, pk = SIX, SIZES["pack"]
    k, x0, y0 = 1.25, 90, 150
    X = lambda mm: x0 + k * mm
    Y = lambda mm: y0 + k * mm
    L, W, t, wd, ww, ex = z["L"], z["W"], z["t"], z["wheel_d"], z["wheel_w"], z["ex"]
    ml, md = z["motor"]
    wy = t + 7 + ww / 2                       # wheel centre in from the side
    yi = t + z["chan"]                        # outer face of the tray wall
    shown = 6                                 # centre drop as drawn in the side view
    s = Svg(1210, 1080, "Sketch 5: six-wheel base, omni corners (v2)", "Front is to the left. Top: from above, lid "
            "shown as an outline. Bottom: from the side. 457 square. Guesses are listed in the notes.")
    s.rect(X(0), Y(0), k * L, k * W, fill=FILL, stroke=LID, sw=2.5)
    s.rect(X(t), Y(yi), k * (L - 2 * t), k * (W - 2 * yi), fill=TRAYFILL, stroke=TRAY, sw=2.5)
    xs = (ex, L / 2, L - ex)
    for side_y, inn in ((wy, 1), (W - wy, -1)):
        b1 = side_y + inn * (ww / 2 + 7)      # front loop
        b2 = b1 + inn * 9                     # rear loop
        s.line(X(ex), Y(b1), X(L / 2), Y(b1), sw=4)
        s.line(X(L / 2), Y(b2), X(L - ex), Y(b2), sw=4)
        for wx, by in ((ex, b1), (L / 2, b1), (L / 2, b2), (L - ex, b2)):
            s.rect(X(wx - 9), Y(by - 4), k * 18, k * 8, fill=INK)
        for i, wx in enumerate(xs):
            omni = i != 1
            s.rect(X(wx - wd / 2), Y(side_y - ww / 2), k * wd, k * ww, rx=6,
                   fill=OFILL if omni else TFILL, stroke=OMNI if omni else INK)
            if omni:
                for r_ in (-32, 0, 32):
                    s.rect(X(wx + r_ - 10), Y(side_y - 6), k * 20, k * 12, rx=5, fill="white", stroke=OMNI, sw=1)
        m0 = yi + t + z["doubler"] if inn == 1 else W - yi - t - z["doubler"]
        s.rect(X(L / 2 - md / 2), Y(min(m0, m0 + inn * ml)), k * md, k * ml, fill="white", stroke=SOFT, rx=4)
        s.text(X(L / 2 - md / 2 - 5), Y(m0 + inn * 60) + 4, "motor", size=10, fill=SOFT, anchor="end")
    for wx in (ex, L - ex):
        for a_, b_ in ((-20, -6), (-20, -34)):
            s.line(X(wx), Y(a_), X(wx), Y(b_), stroke=OMNI, sw=2, arrow=True)
    for wx, lab, col in ((ex, "omni", OMNI), (L / 2, "traction", INK), (L - ex, "omni", OMNI)):
        s.text(X(wx), Y(-44), lab, size=12, fill=col, anchor="middle", weight="bold")
    s.circle(X(L / 2), Y(W / 2), 6, fill=RED, stroke=RED)
    # packs under the rear rack, and the hole in the lid above them
    pl, pw, ph = pk
    px = 270
    s.rect(X(px - 8), Y(W / 2 - pw - 14), k * (pl + 56), k * (2 * pw + 28), fill="white", stroke=GREEN, dash="6 4")
    for i, py in enumerate((W / 2 - pw - 5, W / 2 + 5)):
        s.rect(X(px), Y(py), k * pl, k * pw, fill="#dcefe2", stroke=GREEN)
        s.rect(X(px + pl - 8), Y(py + 12), k * 8, k * (pw - 24), fill=GREEN, stroke=GREEN)
        s.text(X(px + pl / 2 - 4), Y(py + pw / 2) + 4, f"pack {'AB'[i]}", size=12, fill=GREEN, anchor="middle")
        s.line(X(px + pl + 4), Y(py + pw / 2), X(px + pl + 40), Y(py + pw / 2), stroke=GREEN, arrow=True)
    # front electronics bay
    s.rect(X(46), Y(yi + 50), k * 130, k * (W - 2 * yi - 100), fill="white", stroke=SOFT, dash="5 3")
    s.text(X(111), Y(W / 2 - 28), "controller,\nconverters,\nfuses, micro,\nbase Pi", size=11, fill=SOFT, anchor="middle")
    # two rack footprints
    rw, rd = z["rack"]
    ry0 = (W - rw) / 2
    for n, rx0 in enumerate((L / 2 - rd, L / 2)):
        s.rect(X(rx0 + 1.5), Y(ry0), k * (rd - 3), k * rw, fill="none", stroke=BLUE, sw=2, dash="10 4")
        s.text(X(rx0 + (60 if n == 0 else rd - 60)), Y(ry0 + rw) - 8, ("front rack", "rear rack")[n], size=11, fill=BLUE, anchor="middle")
    s.circle(X(L / 2), Y(W / 2), 6, fill=RED, stroke=RED)
    s.text(X(L), Y(W) + 16, "lid outside = FTC envelope, 457 square", size=11, fill=SOFT, anchor="end")

    # side view, lined up under the top view
    stub = 70
    yf = Y(W) + 70 + k * (z["deck"] + t + stub)
    Z = lambda mm: yf - k * mm
    top = z["deck"] + t
    s.line(X(-40), yf, X(L + 40), yf, stroke=SOFT)
    s.rect(X(0), Z(top), k * L, k * z["fold"], stroke=LID, sw=2.5)
    s.line(X(t), Z(z["clear"]), X(L - t), Z(z["clear"]), stroke=TRAY, sw=3)
    zb = z["clear"] + t + SIZES["pack_mount"]
    s.rect(X(px), Z(zb + ph), k * pl, k * ph, fill="#dcefe2", stroke=GREEN)
    s.line(X(px + pl / 2), Z(zb + ph + 4), X(px + pl / 2), Z(top + 48), stroke=GREEN, arrow=True)
    r = wd / 2
    axz = lambda i: r + (z["drop"] if i != 1 else 0) + (shown - z["drop"] if i != 1 else 0)
    for i0, i1 in ((0, 1), (1, 2)):
        for d in (-12, 12):
            s.line(X(xs[i0]), Z(axz(i0) + d), X(xs[i1]), Z(axz(i1) + d), sw=2.5)
    for i, wx in enumerate(xs):
        omni = i != 1
        s.circle(X(wx), Z(axz(i)), k * r, fill=OFILL if omni else TFILL, stroke=OMNI if omni else INK)
        s.circle(X(wx), Z(axz(i)), k * 12, fill=INK)
    for n, rx0 in enumerate((L / 2 - rd, L / 2)):
        s.rect(X(rx0 + 1.5), Z(top + stub), k * (rd - 3), k * stub, fill="none", stroke=BLUE, sw=2, dash="10 4")
        if n == 0:
            s.line(X(rx0 + 12), Z(top + 44.45), X(rx0 + rd - 12), Z(top + 44.45), stroke=BLUE, sw=1)
            s.text(X(rx0 + rd / 2), Z(top + 18), "bottom shelf", size=10, fill=BLUE, anchor="middle")
    s.text(X(L / 2 + 60), Z(top + 52), "no bottom\nshelf", size=10, fill=BLUE, anchor="middle")
    s.text(X(ex), yf + 18, "omni, about 3 mm up", size=11, fill=OMNI, anchor="middle")
    s.text(X(L / 2), yf + 18, "traction, about 3 mm lower", size=11, anchor="middle")
    s.text(X(L - ex), yf + 18, "omni, about 3 mm up", size=11, fill=OMNI, anchor="middle")
    s.text(X(36), yf + 52, "FRONT", size=12, fill=SOFT, weight="bold")
    s.line(X(30), yf + 48, X(-15), yf + 48, stroke=SOFT, arrow=True)

    cx = X(L) + 75
    notes = [
        (INK, "Two motors, one per side, each on a centre\nwheel's axle. Two belt loops per side: one to\nthe front wheel, one to the rear wheel. Two\npulleys on each centre axle, no tensioner."),
        (TRAY, "Purple: the tray, the bottom plate with its\nsides folded up. The motors bolt to those\nwalls. Black outline: the lid, the top plate\nwith its sides folded down. Each wheel runs\nbetween a tray wall and a lid flange."),
        (TFILL, "Centre wheels: rubber. Corner wheels: omni,\nfree sideways (arrows). All about 102 across."),
        (RED, "Red dot: the point the robot turns about."),
        (BLUE, "Two 10-inch racks, 280 x 200 each, front and\nback. Together 400 long: they fit with 57 to\nspare."),
        (GREEN, "Packs sit under the rear rack. Dashed green:\na hole in the lid. With no bottom shelf in\nthat rack you reach in, slide a pack back and\nlift it out. The slide travel is a guess."),
        (SOFT, "Motor: 116.5 long, 37.5 across (spec sheet).\nGuesses: wheel width 30, channel 60, centre\ndrop 3 (drawn at 6 in the side view),\nclearance 28. Dashed bay at the front:\nelectronics."),
    ]
    yy = Y(0) + 8
    for col, tx in notes:
        s.rect(cx, yy - 10, 10, 10, fill=col, stroke=col)
        s.text(cx + 18, yy, tx, size=11.5)
        yy += (tx.count("\n") + 1) * 14.5 + 20
    s.text(cx, Z(top) + 10, "Side view. Racks cut off at the top.\nDrawn level: in use the robot tips until\none end pair touches, and the packs make\nthat the rear pair.", size=11.5)
    s.save("5_six_wheel")


def frame():
    """The folded-plate frame: cross-section at the centre axle, and the two flat blanks."""
    z, pk = SIX, SIZES["pack"]
    W, t, wd, ww, f = z["W"], z["t"], z["wheel_d"], z["wheel_w"], z["fold"]
    ml, md = z["motor"]
    deck, clear, lip, chan = z["deck"], z["clear"], z["lip"], z["chan"]
    k, x0, zf = 2.0, 150, 450
    X = lambda mm: x0 + k * mm
    Z = lambda mm: zf - k * mm
    s = Svg(1240, 990, "Sketch 6: folded-plate frame (mock-up)", "Top: cut across the robot at the centre axle, seen "
            "from the front. Bottom: the two flat blanks. Sizes in mm; guesses are listed.")

    def bar(y1, z1, y2, z2, col):
        s.rect(X(min(y1, y2)), Z(max(z1, z2)), k * abs(y2 - y1), k * abs(z2 - z1), fill=col, stroke=col, sw=1)

    s.line(X(-50), zf, X(W + 50), zf, stroke=SOFT)
    az = wd / 2                                   # centre axle height
    wall = deck - clear                           # tray wall height
    # packs, behind the cut
    for py in (W / 2 - pk[1] - 5, W / 2 + 5):
        s.rect(X(py), Z(clear + t + 15 + pk[2]), k * pk[1], k * pk[2], fill="#f1f8f3", stroke=GREEN, dash="5 3", sw=1)
    s.text(X(W / 2), Z(deck - 12), "packs (behind the cut)", size=11, fill=GREEN, anchor="middle")
    for m in (1, -1):
        F = (lambda y: y) if m == 1 else (lambda y: W - y)
        yi = t + chan
        wyc = t + 7 + ww / 2
        # wheel, pulleys, axle
        s.rect(X(min(F(wyc - ww / 2), F(wyc + ww / 2))), Z(wd), k * ww, k * wd, fill=TFILL, rx=6)
        for q in (0, 9):
            y1 = wyc + ww / 2 + 3 + q
            s.rect(X(min(F(y1), F(y1 + 8))), Z(az + 13), k * 8, k * 26, fill=INK)
        s.line(X(F(-6)), Z(az), X(F(yi + t)), Z(az), sw=3)
        for yb in (t / 2, yi + t / 2):
            s.rect(X(F(yb) - 6), Z(az + 8), 12, k * 16, fill="white", stroke=RED, sw=1.5)
        # lid flange and tray wall + lip
        bar(F(0), deck + t - f, F(t), deck + t, LID)
        bar(F(yi), clear, F(yi + t), deck, TRAY)
        bar(F(yi), deck - t, F(yi + lip), deck, TRAY)
        s.circle(X(F(yi + lip / 2 + 2)), Z(deck + t / 2), 4, fill=RED, stroke=RED)
        # doubler and motor
        bar(F(yi + t), az - 20, F(yi + t + z["doubler"]), az + 24, "#9aa5b1")
        ym = yi + t + z["doubler"]
        s.rect(X(min(F(ym), F(ym + ml))), Z(az + md / 2), k * ml, k * md, fill="white", stroke=SOFT, rx=4)
        s.text(X(F(ym + ml / 2)), Z(az) + 4, "motor 5202", size=11, fill=SOFT, anchor="middle")
    bar(0, deck, W, deck + t, LID)
    bar(t + chan, clear, W - t - chan, clear + t, TRAY)
    # rack stub
    rw = z["rack"][0]
    s.rect(X((W - rw) / 2), Z(deck + t + 40), k * rw, k * 40, fill="none", stroke=BLUE, sw=2, dash="10 4")
    s.text(X(W / 2), Z(deck + t + 18), "10-inch rack, 280 wide (cut off)", size=11, fill=BLUE, anchor="middle")

    def hdim(a, b, zz, label, up=True):
        s.line(X(a), Z(zz), X(b), Z(zz), stroke=SOFT, sw=1)
        for q in (a, b):
            s.line(X(q), Z(zz) - 5, X(q), Z(zz) + 5, stroke=SOFT, sw=1)
        s.text(X((a + b) / 2), Z(zz) + (-7 if up else 16), label, size=11, fill=SOFT, anchor="middle")

    def vdim(yy, a, b, label, left=True):
        s.line(X(yy), Z(a), X(yy), Z(b), stroke=SOFT, sw=1)
        for q in (a, b):
            s.line(X(yy) - 5, Z(q), X(yy) + 5, Z(q), stroke=SOFT, sw=1)
        s.text(X(yy) + (-8 if left else 8), Z((a + b) / 2) + 4, label, size=11, fill=SOFT, anchor="end" if left else "start")

    hdim(0, W, deck + t + 62, "lid 457 outside (18 in)")
    hdim(t + chan, W - t - chan, -16, f"tray floor {W - 2 * (t + chan):.0f}", up=False)
    hdim(t, t + chan, -16, f"{chan}", up=False)
    vdim(-22, deck + t - f, deck + t, f"lid flange {f}")
    vdim(-22, 0, deck + t - f, f"{deck + t - f:.0f}")
    vdim(W + 22, 0, deck + t, f"deck top {deck + t:.0f}", left=False)
    vdim(W / 2 - 110, 0, clear, f"{clear}")
    vdim(W / 2, clear, deck, f"tray wall {wall}", left=False)
    s.text(X(-40), Z(az) - 14, "bearing", size=11, fill=RED, anchor="end")
    s.text(X(-40), Z(az) + 2, "(red box)", size=11, fill=RED, anchor="end")

    # flat blanks
    kb, by0 = 0.42, 590
    lidb = W + 2 * f
    bx = 150
    s.poly([(bx + kb * a, by0 + kb * b) for a, b in [(f, 0), (lidb - f, 0), (lidb - f, f), (lidb, f), (lidb, lidb - f),
           (lidb - f, lidb - f), (lidb - f, lidb), (f, lidb), (f, lidb - f), (0, lidb - f), (0, f), (f, f)]], stroke=LID, sw=2)
    for a in (f, lidb - f):
        s.line(bx + kb * a, by0 + kb * f, bx + kb * a, by0 + kb * (lidb - f), stroke=LID, sw=1, dash="6 4")
        s.line(bx + kb * f, by0 + kb * a, bx + kb * (lidb - f), by0 + kb * a, stroke=LID, sw=1, dash="6 4")
    s.text(bx + kb * lidb / 2, by0 + kb * lidb / 2 - 8, "LID blank\n610 x 610 (24 x 24 in)\n76 squares cut from\nthe corners", size=11.5, anchor="middle")
    s.text(bx + kb * lidb / 2, by0 + kb * lidb + 18, "four flanges fold down", size=11, fill=SOFT, anchor="middle")
    trayw, trayl = W - 2 * (t + chan) + 2 * (wall + lip), z["L"] - 2 * t
    tx = bx + kb * lidb + 90
    s.rect(tx, by0, kb * trayw, kb * trayl, stroke=TRAY, sw=2, fill=TRAYFILL)
    for a in (lip, lip + wall, trayw - lip - wall, trayw - lip):
        s.line(tx + kb * a, by0, tx + kb * a, by0 + kb * trayl, stroke=TRAY, sw=1, dash="6 4")
    s.text(tx + kb * trayw / 2, by0 + kb * trayl / 2 - 8, f"TRAY blank\n{trayw:.0f} x {trayl:.0f}\n({trayw / 25.4:.1f} x {trayl / 25.4:.1f} in)",
           size=11.5, anchor="middle")
    s.text(tx + kb * trayw / 2, by0 + kb * trayl + 18, f"each side: wall {wall} up, then lip {lip} in", size=11, fill=SOFT, anchor="middle")
    s.text(bx, by0 - 14, "Flat blanks (dashed = fold lines), both from 24 in stock", size=12, weight="bold")

    cx = tx + kb * trayw + 60
    notes = [
        (LID, "Lid (black): 24 in square, 3 in flanges folded\ndown on all four sides, corners welded. The\nside flanges carry the outer wheel bearings."),
        (TRAY, f"Tray (purple): floor {W - 2 * (t + chan):.0f} wide, walls folded up\n{wall}, then a {lip} lip turned in and bolted to the\nlid. Walls carry the motors and the inner\nbearings. The lip is our addition."),
        (RED, "Each axle runs in two bearings, one in each\npart. Those holes must line up: locate the\ntray in the lid with tabs or pins, do not\nrely on the folds."),
        (SOFT, "The motor shaft is 24 long, so it does not\nreach across the channel. It needs a coupler\nto an axle that carries the wheel."),
        (INK, "Motor is 2 mm clear of the tray floor.\nSheet drawn 2.3 thick (11 gauge)."),
    ]
    yy = by0 + 8
    for col, tx_ in notes:
        s.rect(cx, yy - 10, 10, 10, fill=col, stroke=col)
        s.text(cx + 18, yy, tx_, size=11.5)
        yy += (tx_.count("\n") + 1) * 14.5 + 18
    s.save("6_frame")


def pods():
    """Eric, 2026-12-01: each wheel channel is one folded U, open side up, riveted to the top plate."""
    z, pk = SIX, SIZES["pack"]
    W, L, t, wd, ww = z["W"], z["L"], z["t"], z["wheel_d"], z["wheel_w"]
    ml, md = z["motor"]
    chan, c, H, fl, ex = 72, 30, 80, 20, 62        # GUESS: inside width, pod underside, wall, flange, end axle inset
    blk = 8                                        # GUESS: bearing block thickness; both blocks inside the channel
    yi = t + chan                                  # outer face of the inner wall
    podw = yi + t
    wyc = t + blk + 3 + ww / 2                     # wheel centre
    s0, s1 = wyc - ww / 2 - 4, wyc + ww / 2 + 4    # wheel slot across the pod floor
    top = c + H
    BOT = "#b26a00"
    k, x0, zf = 2.0, 150, 450
    X = lambda mm: x0 + k * mm
    Z = lambda mm: zf - k * mm
    s = Svg(1240, 1060, "Sketch 7: side pods (mock-up, v2)", "Each wheel channel is one folded U, open side up. Top: cut "
            "across the robot at the centre axle, seen from the front. Bottom: one pod's flat blank. Sizes in mm.")

    def bar(y1, z1, y2, z2, col):
        s.rect(X(min(y1, y2)), Z(max(z1, z2)), k * abs(y2 - y1), k * abs(z2 - z1), fill=col, stroke=col, sw=1)

    s.line(X(-50), zf, X(W + 50), zf, stroke=SOFT)
    az = wd / 2
    for py in (W / 2 - pk[1] - 5, W / 2 + 5):
        s.rect(X(py), Z(c + 15 + pk[2]), k * pk[1], k * pk[2], fill="#f1f8f3", stroke=GREEN, dash="5 3", sw=1)
    s.text(X(W / 2), Z(top - 14), "packs (behind the cut)", size=11, fill=GREEN, anchor="middle")
    for m in (1, -1):
        F = (lambda y: y) if m == 1 else (lambda y: W - y)
        s.rect(X(min(F(wyc - ww / 2), F(wyc + ww / 2))), Z(wd), k * ww, k * wd, fill=TFILL, rx=6)
        for q in (0, 9):
            y1 = wyc + ww / 2 + 3 + q
            s.rect(X(min(F(y1), F(y1 + 8))), Z(az + 13), k * 8, k * 26, fill=INK)
        s.line(X(F(t)), Z(az), X(F(podw)), Z(az), sw=3)
        for yb in (t, yi - blk):
            s.rect(X(min(F(yb), F(yb + blk))), Z(az + 14), k * blk, k * 28, fill="white", stroke=RED, sw=1.5)
        # the pod: outer wall, floor either side of the wheel slot, inner wall, two flanges
        bar(F(0), c, F(t), top, TRAY)
        bar(F(0), c, F(s0), c + t, TRAY)
        bar(F(s1), c, F(podw), c + t, TRAY)
        bar(F(yi), c, F(podw), top, TRAY)
        bar(F(t), top - t, F(t + fl), top, TRAY)
        bar(F(podw), top - t, F(podw + fl), top, TRAY)
        for yr in (t + fl / 2, podw + fl / 2):
            s.circle(X(F(yr)), Z(top + t / 2), 4, fill=RED, stroke=RED)
        s.circle(X(F((s1 + podw) / 2 + 1)), Z(c - t / 2), 4, fill=BOT, stroke=INK)
        ym = podw + z["doubler"]
        bar(F(podw), az - 20, F(ym), az + 24, "#9aa5b1")
        s.rect(X(min(F(ym), F(ym + ml))), Z(az + md / 2), k * ml, k * md, fill="white", stroke=SOFT, rx=4)
        s.text(X(F(ym + ml / 2)), Z(az) + 4, "motor 5202", size=11, fill=SOFT, anchor="middle")
    bar(0, top, W, top + t, LID)
    bar(s1 + 2, c - t, W - s1 - 2, c, BOT)
    rw = z["rack"][0]
    s.rect(X((W - rw) / 2), Z(top + t + 40), k * rw, k * 40, fill="none", stroke=BLUE, sw=2, dash="10 4")
    s.text(X(W / 2), Z(top + t + 18), "10-inch rack, 280 wide (cut off)", size=11, fill=BLUE, anchor="middle")

    def hdim(a, b, zz, label, up=True):
        s.line(X(a), Z(zz), X(b), Z(zz), stroke=SOFT, sw=1)
        for q in (a, b):
            s.line(X(q), Z(zz) - 5, X(q), Z(zz) + 5, stroke=SOFT, sw=1)
        s.text(X((a + b) / 2), Z(zz) + (-7 if up else 16), label, size=11, fill=SOFT, anchor="middle")

    def vdim(yy, a, b, label, left=True):
        s.line(X(yy), Z(a), X(yy), Z(b), stroke=SOFT, sw=1)
        for q in (a, b):
            s.line(X(yy) - 5, Z(q), X(yy) + 5, Z(q), stroke=SOFT, sw=1)
        s.text(X(yy) + (-8 if left else 8), Z((a + b) / 2) + 4, label, size=11, fill=SOFT, anchor="end" if left else "start")

    hdim(0, W, top + t + 62, "top plate 457 (18 in), flat")
    hdim(0, podw, -16, f"pod {podw:.0f}", up=False)
    hdim(s1 + 2, W - s1 - 2, -40, f"bottom panel {W - 2 * (s1 + 2):.0f}, flat, screwed on", up=False)
    vdim(-22, c, top, f"pod wall {H}")
    vdim(-22, 0, c, f"{c}")
    vdim(W + 22, 0, top + t, f"top {top + t:.0f}", left=False)
    s.text(X(W + 34), Z(c) + 2, "bearing blocks (red),\nboth inside the channel", size=11, fill=RED)
    s.text(X(podw + fl + 8), Z(top) + 16, "rivets (red dots)", size=11, fill=RED)
    s.text(X(podw + 12), Z(c) + 22, "screw into a rivet nut", size=11, fill=BOT)

    # flat blank of one pod, outer side at the top
    kb, bx, by0 = 0.9, 150, 650
    strips = [("flange", fl), ("outer wall", H), ("floor", podw), ("inner wall", H), ("flange", fl)]
    bw = sum(v for _, v in strips)
    s.rect(bx, by0, kb * L, kb * bw, stroke=TRAY, sw=2, fill=TRAYFILL)
    yy, edges = 0, []
    for name, v in strips:
        edges.append((name, yy, yy + v))
        yy += v
        if yy < bw:
            s.line(bx, by0 + kb * yy, bx + kb * L, by0 + kb * yy, stroke=TRAY, sw=1, dash="6 4")
    for name, a, b in edges:
        s.text(bx - 8, by0 + kb * (a + b) / 2 + 4, f"{name} {b - a:.0f}", size=11, fill=TRAY, anchor="end")
    fa, wa, fb = edges[2][1], edges[1][1], edges[3][1]
    for i, wx in enumerate((ex, L / 2, L - ex)):
        s.rect(bx + kb * (wx - 54), by0 + kb * (fa + s0), kb * 108, kb * (s1 - s0), fill="white", stroke=TRAY, rx=4)
        h = az - c + (z["drop"] if i != 1 else 0)          # axle height above the pod underside
        s.circle(bx + kb * wx, by0 + kb * (fa - h), 5, fill="white", stroke=RED)
        s.circle(bx + kb * wx, by0 + kb * (fb + h), 5, fill="white", stroke=RED)
        if i == 1:
            for dx, dy in ((-8, -8), (8, -8), (-8, 8), (8, 8)):
                s.circle(bx + kb * (wx + dx), by0 + kb * (fb + h + dy), 1.6, fill=INK, sw=0.5)
    for q in range(8):
        xx = bx + kb * (30 + q * (L - 60) / 7)
        s.circle(xx, by0 + kb * 10, 1.8, fill=RED, stroke=RED, sw=0.5)
        s.circle(xx, by0 + kb * (bw - 10), 1.8, fill=RED, stroke=RED, sw=0.5)
    for xx in (140, 190, 268, 318):
        s.circle(bx + kb * xx, by0 + kb * (fa + (s1 + podw) / 2), 2.2, fill=BOT, stroke=BOT, sw=0.5)
    s.text(bx, by0 - 14, f"One pod, flat: {L} x {bw:.0f} ({L / 25.4:.0f} x {bw / 25.4:.1f} in). Make two, mirrored.",
           size=12, weight="bold")
    s.text(bx + kb * L / 2, by0 + kb * bw + 18, "Dashed: routed fold lines. White slots: the wheels drop out through the floor.\nRed circles: axle holes, cut small, drilled through after folding.",
           size=11, fill=SOFT, anchor="middle")

    cx = bx + kb * L + 60
    notes = [
        (TRAY, "Pod (purple): one sheet folded into a U, open\nside up. It carries the outer bearing, the\ninner bearing and the motor. Four folds, no\nwelds. Both top flanges turn toward the\nmiddle of the robot, so nothing sticks out\npast 457."),
        (LID, "Top plate (black): flat, riveted to both\npods. It closes each U into a box. The racks\nbolt to it."),
        (BOT, "Bottom panel (orange): flat, screwed into\nrivet nuts in the pod floors. Turn the robot\nover and take it off to reach the motors and\nelectronics."),
        (RED, "Axle holes are in one part now. Cut them\nsmall, fold, then drill straight through both\nwalls. End axles 3 higher than the centre."),
        (SOFT, "With the top plate riveted on, belts and\npulleys can only go in through the floor\nslots. Fixed axle holes also mean no belt\nadjustment. Both need an answer."),
    ]
    yy = by0 - 30
    for col, tx_ in notes:
        s.rect(cx, yy - 10, 10, 10, fill=col, stroke=col)
        s.text(cx + 18, yy, tx_, size=11.5)
        yy += (tx_.count("\n") + 1) * 14.5 + 16
    s.save("7_pods")


def baffle():
    """Eric, 2026-12-01: shell with folded sides, a separate thicker inner baffle per side, a flat closing panel."""
    z, pk = SIX, SIZES["pack"]
    W, L, t, wd, ww = z["W"], z["L"], z["t"], z["wheel_d"], z["wheel_w"]
    ml, md = z["motor"]
    f, deck, c = z["fold"], 107, 28                # 3 in flange; deck underside; baffle underside (GUESS)
    chan, blk, tb, ft, fb = 72, 8, 3.3, 25, 20     # GUESS: channel, block, baffle sheet (8 gauge), its two flanges
    yb0 = t + chan                                 # wheel-side face of the baffle
    yb1 = yb0 + tb
    BAF, BOT = "#6b3fa0", "#b26a00"
    k, x0, zf = 2.0, 150, 450
    X = lambda mm: x0 + k * mm
    Z = lambda mm: zf - k * mm
    s = Svg(1240, 1010, "Sketch 8: shell and inner baffles (mock-up)", "Top: cut across the robot at the centre axle, "
            "seen from the front. Bottom: the flat blanks. Sizes in mm; most are guesses.")

    def bar(y1, z1, y2, z2, col):
        s.rect(X(min(y1, y2)), Z(max(z1, z2)), k * abs(y2 - y1), k * abs(z2 - z1), fill=col, stroke=col, sw=1)

    s.line(X(-50), zf, X(W + 50), zf, stroke=SOFT)
    az = wd / 2
    wyc = t + blk + 3 + ww / 2
    for py in (W / 2 - pk[1] - 5, W / 2 + 5):
        s.rect(X(py), Z(c + 15 + pk[2]), k * pk[1], k * pk[2], fill="#f1f8f3", stroke=GREEN, dash="5 3", sw=1)
    s.text(X(W / 2), Z(deck - 14), "packs (behind the cut)", size=11, fill=GREEN, anchor="middle")
    for m in (1, -1):
        F = (lambda y: y) if m == 1 else (lambda y: W - y)
        s.rect(X(min(F(wyc - ww / 2), F(wyc + ww / 2))), Z(wd), k * ww, k * wd, fill=TFILL, rx=6)
        for q in (0, 9):
            y1 = wyc + ww / 2 + 3 + q
            s.rect(X(min(F(y1), F(y1 + 8))), Z(az + 13), k * 8, k * 26, fill=INK)
        s.line(X(F(t)), Z(az), X(F(yb1)), Z(az), sw=3)
        for yb in (t, yb0 - blk):
            s.rect(X(min(F(yb), F(yb + blk))), Z(az + 14), k * blk, k * 28, fill="white", stroke=RED, sw=1.5)
        bar(F(0), deck + t - f, F(t), deck + t, LID)                 # shell side
        bar(F(yb0), c, F(yb1), deck, BAF)                            # baffle web
        bar(F(yb1), deck - tb, F(yb1 + ft), deck, BAF)               # top flange, toward the middle
        bar(F(yb0 - fb), c, F(yb0), c + tb, BAF)                     # bottom flange, toward the wheel
        s.circle(X(F(yb1 + ft / 2)), Z(deck + t / 2), 4, fill=RED, stroke=RED)
        s.circle(X(F(yb0 - fb / 2)), Z(c - t / 2), 4, fill=BOT, stroke=INK)
        s.rect(X(min(F(yb1), F(yb1 + ml))), Z(az + md / 2), k * ml, k * md, fill="white", stroke=SOFT, rx=4)
        s.text(X(F(yb1 + ml / 2)), Z(az) + 4, "motor 5202", size=11, fill=SOFT, anchor="middle")
    bar(0, deck, W, deck + t, LID)
    bar(yb0 - fb, c - t, W - yb0 + fb, c, BOT)
    rw = z["rack"][0]
    s.rect(X((W - rw) / 2), Z(deck + t + 40), k * rw, k * 40, fill="none", stroke=BLUE, sw=2, dash="10 4")
    s.text(X(W / 2), Z(deck + t + 18), "10-inch rack, 280 wide (cut off)", size=11, fill=BLUE, anchor="middle")

    def hdim(a, b, zz, label, up=True):
        s.line(X(a), Z(zz), X(b), Z(zz), stroke=SOFT, sw=1)
        for q in (a, b):
            s.line(X(q), Z(zz) - 5, X(q), Z(zz) + 5, stroke=SOFT, sw=1)
        s.text(X((a + b) / 2), Z(zz) + (-7 if up else 16), label, size=11, fill=SOFT, anchor="middle")

    def vdim(yy, a, b, label, left=True):
        s.line(X(yy), Z(a), X(yy), Z(b), stroke=SOFT, sw=1)
        for q in (a, b):
            s.line(X(yy) - 5, Z(q), X(yy) + 5, Z(q), stroke=SOFT, sw=1)
        s.text(X(yy) + (-8 if left else 8), Z((a + b) / 2) + 4, label, size=11, fill=SOFT, anchor="end" if left else "start")

    hdim(0, W, deck + t + 62, "shell 457 outside (18 in)")
    hdim(t, yb0, -16, f"channel {chan}", up=False)
    hdim(yb0 - fb, W - yb0 + fb, -40, f"bottom panel {W - 2 * (yb0 - fb):.0f}, flat, screwed on", up=False)
    vdim(-22, deck + t - f, deck + t, f"shell side {f}")
    vdim(-22, 0, deck + t - f, f"{deck + t - f:.0f}")
    vdim(W + 22, 0, deck + t, f"top {deck + t:.0f}", left=False)
    vdim(W / 2, c, deck, f"baffle {deck - c}", left=False)
    s.text(X(yb1 + ft + 6), Z(deck) + 16, "rivets", size=11, fill=RED)
    s.text(X(yb1 + 14), Z(c) + 22, "screw into a rivet nut", size=11, fill=BOT)

    # flat blanks
    kb, by0, bx = 0.36, 620, 150
    lb = W + 2 * f
    s.poly([(bx + kb * a, by0 + kb * b) for a, b in [(f, 0), (lb - f, 0), (lb - f, f), (lb, f), (lb, lb - f), (lb - f, lb - f),
           (lb - f, lb), (f, lb), (f, lb - f), (0, lb - f), (0, f), (f, f)]], stroke=LID, sw=2)
    for a in (f, lb - f):
        s.line(bx + kb * a, by0 + kb * f, bx + kb * a, by0 + kb * (lb - f), stroke=LID, sw=1, dash="6 4")
        s.line(bx + kb * f, by0 + kb * a, bx + kb * (lb - f), by0 + kb * a, stroke=LID, sw=1, dash="6 4")
    s.text(bx + kb * lb / 2, by0 + kb * lb / 2 - 14, "SHELL\n610 x 610\n(24 x 24 in)\n11 gauge", size=11.5, anchor="middle")
    bw, bl = ft + (deck - c) + fb, L - 2 * t
    tx = bx + kb * lb + 50
    for n in range(2):
        yy = by0 + n * (kb * bw + 34)
        s.rect(tx, yy, kb * bl, kb * bw, stroke=BAF, sw=2, fill=TRAYFILL)
        for a in (ft, ft + deck - c):
            s.line(tx, yy + kb * a, tx + kb * bl, yy + kb * a, stroke=BAF, sw=1, dash="6 4")
        s.text(tx + kb * bl / 2, yy + kb * bw + 14, f"BAFFLE {bl:.0f} x {bw:.0f}, 8 gauge", size=11, anchor="middle")
    pw_ = W - 2 * (yb0 - fb)
    yy = by0 + 2 * (kb * bw + 34) + 4
    s.rect(tx, yy, kb * bl, kb * pw_ * 0.28, stroke=BOT, sw=2, fill="#fdf3e3")
    s.text(tx + kb * bl / 2, yy + kb * pw_ * 0.28 + 14, f"BOTTOM PANEL {bl:.0f} x {pw_:.0f}, drawn cut short", size=11, anchor="middle")
    s.text(bx, by0 - 14, "Flat blanks (dashed = routed fold lines)", size=12, weight="bold")

    cx = tx + kb * bl + 50
    notes = [
        (LID, "Shell (black): the top with all four sides\nfolded down 3 in, from a 24 in square. The\nsides carry the outer bearing blocks. It\ncould be turned over to be the bottom; then\nthe wheels need slots in it."),
        (BAF, "Baffle (purple), one per side: a separate Z,\ndrawn in thicker 8 gauge. It carries the motor\nand the inner bearing blocks. Top flange\nriveted to the shell."),
        (BOT, "Bottom panel (orange): flat, screwed into\nrivet nuts in the baffles' lower flanges. It\ncarries nothing, so it comes off freely."),
        (RED, "Wheels, belts and pulleys are open from\nbelow: no slots, and nothing is trapped."),
        (SOFT, "The two bearings of an axle are on two parts\nagain. But shell and baffles are riveted for\ngood, so they act as one unit. Rivet with the\naxles in place, or drill through afterwards."),
    ]
    yy = by0 + 4
    for col, tx_ in notes:
        s.rect(cx, yy - 10, 10, 10, fill=col, stroke=col)
        s.text(cx + 18, yy, tx_, size=11.5)
        yy += (tx_.count("\n") + 1) * 14.5 + 16
    s.save("8_baffle")


if __name__ == "__main__":
    power()
    side()
    top()
    pinwheel()
    six_wheel()
    frame()
    pods()
    baffle()
