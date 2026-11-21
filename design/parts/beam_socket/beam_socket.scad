// Beam socket: holds the foot of a vertical TETRIX MAX channel (288 mm) on the
// X-drive chassis corner. CONCEPT v1 (2026-11-21). Eric chose the collar variant.
//
// Datum: origin at the centre of the channel's outside footprint, on the face the
// channel's bottom end rests on. Z up, along the channel. Closed web of the channel
// faces +Y (outboard, away from the robot); open side faces -Y (robot interior),
// as in photo 20261121-083401-Mount.jpg. Flanges at +-X.
//
// How it holds the beam: the part is a block with a U-shaped slot the channel slides
// into. The material inside the U (the "plug") fills the channel, so through-bolts
// clamp flange - plug - flange solid instead of crushing an empty U.
//   variant = "collar": plug + outside collar (like Eric's clay mock-up)
//   variant = "plug":   plug only, no collar; the channel's outside is bare
//
// Foot (v1): a floor under the collar plus a TAB that runs out along the top of the
// bent motor arm toward the wheel, as in Eric's clay (photo 083345). The tab holds the
// socket down by REUSING the two screws already on top of the arm at the wheel end
// (photo 083355): longer screws go through the tab into the same holes, so nothing
// new has to be drilled or reached under the arm. A gusset ties the collar to the tab.
// Eric (2026-11-21): "This thing isn't getting knocked around much ... It just needs
// to not shift around." Bolting up through the floor under the beam is possible but hard.
//
// On the robot (Eric, 2026-11-21, photo 085928-Bracket-top): every vertical's OPEN
// side faces across the robot toward the opposite vertical, so the web faces outboard.
// Left front corner: channel +Y (web) = robot left, -Y (open) = robot right,
// +X = robot front. The arm runs out diagonally to the front-left = channel +X+Y (45°).
// side = "right" mirrors the part (mirror X) for the right front corner, whose web
// faces robot right. (v1 first draft had the web facing the robot front: wrong.)

include <../../lib/tetrix.scad>
include <../../lib/gobilda_1108.scad>   // bent plate outline and holes, generated from the STEP

part    = "assembly";   // [assembly, print]
variant = "collar";     // [collar] -- "plug" (v0 option B) was rejected 2026-11-21
show_channel = true;
channel_len  = 288;      // [32, 96, 160, 288, 416] shorter for pictures

/* [Measured] */
// (none yet: all channel numbers come from the vendor STEP via lib/tetrix.scad)

side    = "left";       // [left, right]

/* [From the bent plate, goBILDA 1108-0002-0003 STEP] (v2, 2026-11-21)
   The socket stands on the TOP bent plate of a wheel arm. Its chassis-side face is on
   the line through the inner arm's Ø14 hole, where the chassis end plate's edge is
   (Eric, photo 091432); the beam centre is therefore 20.3 from that line, on the inner
   arm's axis, 33.94 - 20.3 = 13.64 short of the bend hole. The tab runs from the bend
   hole down the wheel arm (135° from the inner arm) to the arm's end. */
tab_angle   = 45;       // wheel-arm direction in the channel frame: 45 or 135 (see frame.scad)
bend_off    = 33.94 - (tx_outer/2 + 0.3 + 4);   // beam centre -> bend hole, along channel +Y (13.64)
tab_w       = 40;       // plate width
wheel_hole  = 33.94;    // bend hole -> wheel arm's Ø14 hole
tab_len     = wheel_hole + 20;      // bend hole -> wheel arm end (53.94)
screw_dist  = wheel_hole + 16;      // bend hole -> the two end-corner holes (49.94)
screw_pitch = 32;       // end-corner holes, across the arm
tab_drop    = 0;        // socket floor and tab both sit on the top bent plate

/* v3 (2026-11-21, Eric's annotated drawing): the foot IS the bent plate's outline.
   Over the chassis (the inner arm beyond the Ø14-hole line) it steps up 5 mm: the
   bent plate sits inside the channel, under its top flange, and the end flat is on top. Screws through the foot, all into existing plate holes:
     red  bp_motor_screws   - the two motor screws at the wheel arm's end (lengthen)
     blue bp_chassis_screws - the screws joining the plate to the end flat (lengthen)
     blue bp_wheel_holes    - wheel arm, bend-side corners (punch through)
   (v3 used one plate, 2.5 mm; Eric corrected it to two plates, 5 mm.) */
step_h      = 5;        // MEASURED (Eric, 2026-11-21): TWO plates lie on the bent plate there -
                        // the channel's top flange and the end flat - so the foot steps up 5 mm.
                        // 2026-11-21 (Eric): one end of the chassis is back to ONE plate there,
                        // so that pair is printed with step_h = 2.5 (beam_socket_<angle>_step2.5.stl)

/* [Our picks] */
clr      = 0.3;         // PICK: gap per side between printed part and aluminium
depth    = 32;          // PICK: how far the channel goes into the socket (2 hole pitches)
foot_t   = 5;           // PICK: floor and tab thickness
screw_d  = 4.4;         // PICK: M4 clearance for the arm screws (goBILDA), prints small
head_d   = 8.5;         // PICK: room for an M4 socket head round each screw (gusset keep-out)
gusset_t = 6;           // PICK: gusset rib thickness
gusset_h = 24;          // PICK: gusset height where it meets the collar
collar_t = 4;           // PICK: collar wall thickness
bolt_d   = 3.5;         // PICK: M3 through-bolts; printed holes come out small
nut_af   = 5.5 + 0.4;   // PICK: M3 nut across flats + print allowance
nut_h    = 2.6;         // PICK: nut pocket depth
eps      = 0.01;
$fn      = 64;

// Bolt positions, in channel coordinates (z from the channel's bottom end).
// X-bolts run through both flanges at y=0; Y-bolts run through the web at x=+-8.
// They are on different z so they never cross.
x_bolts = [8, 24];      // z
// v4: only the web bolt on the side away from the gusset (the gusset leaves the collar
// near the web's other bolt hole and would sit on its head).
y_bolts = [[16, cos(tab_angle) > 0 ? -8 : 8]];  // [z, x]

outer = tx_outer + 2*clr + 2*collar_t;

module u_slot_2d() tx_u_slot_2d(clr);   // shared shapes in lib/tetrix.scad
module plug_2d()   tx_plug_2d(clr);

module hex_pocket(len) { rotate([0, 0, 30]) cylinder(d = nut_af / cos(30), h = len, $fn = 6); }

module bolts() {
    span = outer + 2;
    for (z = x_bolts) translate([0, 0, z]) {
        rotate([0, 90, 0]) cylinder(d = bolt_d, h = span, center = true);
        // nut pocket on -X outside face (collar) - in plug variant the nut sits on the aluminium
        if (variant == "collar")
            translate([-outer/2 - eps, 0, 0]) rotate([0, 90, 0]) rotate([0,0,90]) hex_pocket(nut_h + eps);
    }
    for (b = y_bolts) translate([b[1], 0, b[0]]) {
        rotate([90, 0, 0]) cylinder(d = bolt_d, h = span, center = true);
        // nut pocket on the -Y face (front of plug/collar)
        y_front = (variant == "collar") ? -outer/2 : -tx_outer/2;
        translate([0, y_front - eps, 0]) rotate([-90, 0, 0]) hex_pocket(nut_h + eps);
    }
}

// Along-the-arm frame: origin at the bend hole, local +X down the wheel arm.
// The bend is on the inner arm's axis (channel X), on the same side as the arm points.
// v4 (chassis drawing v2, 2026-11-21): the vertical's OPEN side (-Y) faces the end flat's
// edge and the robot's middle; the WEB (+Y) faces out toward the bend. So the inner arm
// runs along channel Y: bend hole at +Y, wheel arm at tab_angle (45 or 135).
bend_xy = [0, bend_off];
module along_arm() translate(bend_xy) rotate([0, 0, tab_angle]) children();

// Screw positions (plan), for reuse by drawings.
function arm_screws() = [for (s = [-1, 1])
    bend_xy + [screw_dist * cos(tab_angle) - s * screw_pitch/2 * sin(tab_angle),
               screw_dist * sin(tab_angle) + s * screw_pitch/2 * cos(tab_angle)]];

// The bent plate's frame placed in the socket frame: bend hole at bend_xy, inner arm
// pointing back under the collar, wheel arm along tab_angle.
module in_bend_frame() translate(bend_xy) rotate([0, 0, -90])
    if (cos(tab_angle) > 0) children(); else mirror([0, 1, 0]) children();

module foot() in_bend_frame() {
    // on the bent plate: from the bend up to the Ø14-hole line
    translate([0, 0, -foot_t]) linear_extrude(foot_t)
        intersection() { polygon(bp_outline); translate([-200, -200]) square([200 + bp_arm, 400]); }
    // over the chassis end flat: stepped up by the flat's thickness
    translate([0, 0, -foot_t + step_h]) linear_extrude(foot_t)
        intersection() { polygon(bp_outline); translate([bp_arm - 0.5, -200]) square([200, 400]); }  // 0.5 into the collar to fuse
}

module foot_screws() in_bend_frame()
    for (p = concat(bp_motor_screws, bp_wheel_holes, bp_chassis_screws))
        translate([p[0], p[1], -foot_t - 1]) cylinder(d = screw_d, h = foot_t + step_h + 2);

module gusset() {
    // rib on the tab's centreline, from the collar out to short of the screws
    g_end  = screw_dist - head_d - 2;
    // distance from the bend hole to the collar's edge along the arm
    g_edge = min((outer/2) / abs(cos(tab_angle)), (outer/2 - bend_off) / abs(sin(tab_angle))) - 1;
    along_arm() hull() {
        translate([g_edge, -gusset_t/2, -tab_drop]) cube([eps, gusset_t, gusset_h + tab_drop]);
        translate([g_end, -gusset_t/2, -tab_drop]) cube([eps, gusset_t, eps]);
        translate([0, -gusset_t/2, -tab_drop]) cube([eps, gusset_t, gusset_h + tab_drop]);
    }
}

module socket_body() {
    difference() {
        union() {
            translate([-outer/2, -outer/2, -foot_t]) cube([outer, outer, depth + foot_t]);
            foot();
            gusset();
        }
        translate([0, 0, 0]) linear_extrude(depth + 1) u_slot_2d();
        bolts();
        foot_screws();
    }
}

module socket() { if (side == "right") mirror([1, 0, 0]) socket_body(); else socket_body(); }

assert(variant == "collar", "v1 is the collar variant (Eric, 2026-11-21)");
assert(screw_dist + screw_d/2 + 1 <= tab_len, "arm screws fall off the end of the tab");
assert(screw_pitch/2 + screw_d/2 + 1 <= tab_w/2, "arm screws fall off the side of the tab");
echo(str("arm screws at ", arm_screws(), ", beam centre to screw line ",
         norm(bend_xy + screw_dist * [cos(tab_angle), sin(tab_angle)])));

module beam() { color("silver", 0.9) tetrix_channel(channel_len); }

// Grey rods showing where the bolts go (pictures only).
module bolt_rods() {
    L = (variant == "collar" ? outer : tx_outer) + 6;
    color("dimgray") {
        for (z = x_bolts) translate([0, 0, z]) rotate([0, 90, 0]) cylinder(d = 3, h = L, center = true);
        for (b = y_bolts) translate([b[1], 0, b[0]]) rotate([90, 0, 0]) cylinder(d = 3, h = L, center = true);
    }
}

// Bolts must land on real channel holes: flanges have a small hole on the
// centreline at z = 8, 24; the web has small holes at x = +-8 at z = 16.
for (z = x_bolts) assert((z - 8) % 16 == 0, str("X-bolt at z=", z, " misses a flange hole"));
for (b = y_bolts) assert((b[0] - 16) % 32 == 0 && abs(b[1]) == 8, "Y-bolt misses a web hole");

cutaway = false;        // cut away the -Y half at y = 0 to show the bolts and plug

piece = "all";          // [all, body, channel, bolts] one piece alone, for the 3D viewer

if (part == "assembly") {
    intersection() {
        union() {
            if (piece == "all" || piece == "body") color("limegreen") socket();
            if ((piece == "all" && show_channel) || piece == "channel") beam();
            if (piece == "all" || piece == "bolts") bolt_rods();
        }
        if (cutaway) translate([-200, 0, -50]) cube(400);
        else translate([-200, -200, -50]) cube(1000);
    }
} else if (part == "print") {
    translate([0, 0, foot_t + tab_drop]) socket();
}

echo(str("socket outside ", variant == "collar" ? outer : "plug only", " mm, depth ", depth,
         ", plug ", tx_outer - 2*tx_wall - 2*clr, " x ", tx_outer - tx_wall - clr, " mm"));

// Foot screws must clear the collar so their heads seat on the foot (M4 head Ø7).
function to_socket(p) = bend_xy + (cos(tab_angle) > 0 ? [p[1], -p[0]] : [-p[1], -p[0]]);
for (p = concat(bp_motor_screws, bp_wheel_holes, bp_chassis_screws)) let(q = to_socket(p))
    assert(max(abs(q[0]), abs(q[1])) >= outer/2 + 3.5, str("screw head at ", q, " runs into the collar"));
// The red motor screws from the plate's CAD must be where the tab maths put them.
for (i = [0, 1]) assert(min([for (q = arm_screws()) norm(q - to_socket(bp_motor_screws[i]))]) < 0.05,
    "motor screws disagree with the plate CAD");
