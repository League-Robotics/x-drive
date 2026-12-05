// Phone holder for the Moto G Play (Eric, 2026-12-05).
//
// Eric's numbers: phone about 75 wide x 150 high x 12 thick in its case; the USB cable comes
// out of the bottom. Bolts on to two of the TETRIX verticals; LEGO pin holes in the back so it
// can be pinned on instead ("the Lego connector holes are probably more important").
//
// v1 (our picks, not confirmed):
//   - One flat part: a pocket for the phone (portrait, screen out) on a back plate one LEGO cell
//     (7.6) thick, the full Part Designer pin-hole grid through it, 9 x 19 holes. A pin pushed in
//     from the pocket side, before the phone goes in, sticks out of the back.
//   - A crossbar through the pocket's middle reaches out to a pad on each of two verticals on
//     the SAME side of the robot (beam centres 240 apart). The pads lie on the verticals'
//     outward web faces. Six 3.8 holes per pad on the TETRIX web pattern (centreline holes at
//     -24, -8, +8, +24 and the two flower holes at +-8 across); use any four, 6-32 x 1/2 socket
//     heads from the outside, nuts inside the channel (reached through its open side).
//   - Pads centred on channel hole 208 (16 + 3 x 64, a flower), so they cover channel z 176..240:
//     clear of the shelf brackets (frame.scad: 128..176) and the top brackets (240..288). The
//     shelf bracket height is the mock-up's pick; check it on the robot.
//   - Phone slides in from the open top. 45 degree lips over the screen edge on the sides and
//     bottom (print without supports). Bottom wall slot for the USB plug, open at the front.
//     Windows in both side walls for the buttons (positions GUESSED; the part is symmetric, so it
//     goes on either side of the robot).
//   - Plus-shaped so it fits the P1P's 256 bed turned 45 degrees: 272 long, 160 tall.
// Printed back face down (pin-hole cones on the bed face), walls up. No supports.
//
// Frame: X along the robot (across the pocket), Y up, Z out of the robot. Z = 0 is the back
// face (on the webs), origin at the pocket's bottom centre line, at the bottom of the plate.
//
// part = assembly | print | holder | phone | screws
include <../../lib/lego_pd.scad>
part = "assembly";

/* [Eric's numbers] */
phone = [75, 150, 12];     // Eric: width, height, thickness with case

/* [Vendor / frame.scad] */
beam_gap = 240;            // frame.scad: beam centres front to back, one side
web_w    = 32;             // TETRIX channel face
tx_hole  = 3.8;            // PICK: 6-32 clearance, printed (TETRIX holes are 3.7)

/* [Our picks] */
nx = 11; ny = 20;          // PICK: back plate in LEGO cells, 87.6 x 159.6
clr     = 0.75;            // PICK: phone to pocket, per side
lip     = 3;               // PICK: lip over the screen edge, 45 degree underside
lip_top = 1;               // PICK: flat on top of the lip
bot_wall = 4;              // PICK: under the phone
usb_w   = 14;              // PICK: USB plug slot, open at the front (micro USB overmold ~11 wide)
btn_win = [70, 125];       // GUESS: button windows, mm up from the pocket floor
bar_h   = 32;              // PICK: crossbar height
pad     = [32, 64];        // PICK: web pad, covers channel z 176..240
bar_y   = 88.5;            // PICK: crossbar centre above the plate bottom = channel hole 208
r       = 2;               // PICK: corner radius

plate_t = pd_cell;                                   // 7.6
W = nx * pd_unit - 2 * pd_edge;                      // 87.6
H = ny * pd_unit - 2 * pd_edge;                      // 159.6
pocket  = [phone[0] + 2 * clr, phone[2] + 1];        // 76.5 wide, 13 deep
wall_w  = (W - pocket[0]) / 2;                       // 5.55
wall_top = plate_t + pocket[1] + lip + lip_top;      // 24.6
L = beam_gap + web_w;                                // 272 overall
assert(wall_w >= 4, "side walls too thin");
assert(bot_wall + phone[1] + clr <= H, "phone longer than the pocket");

// pad holes on the TETRIX web: [across (X), along (Y)] from the pad centre
pad_holes = [[0, -24], [0, -8], [0, 8], [0, 24], [-8, 0], [8, 0]];

module rrect(s) offset(r) offset(-r) square(s, center = true);

module outline2d() {
    translate([0, H/2]) rrect([W, H]);
    translate([0, bar_y]) rrect([L - web_w + 1, bar_h]);
    for (sx = [-1, 1]) translate([sx * beam_gap/2, bar_y]) rrect(pad);
}

// one cell grid, centred on X; the outer columns and the bottom row sit under the walls: skipped
function hole_pts() = [for (i = [1 : nx - 2], j = [1 : ny - 1])
    [(i - (nx - 1)/2) * pd_unit, pd_unit/2 - pd_edge + j * pd_unit]];

// The pocket, cut from a solid block: phone space, the opening between the lips, and a hull
// between them that leaves the lips' undersides at 45 degrees (they print without support).
module pocket_cut() {
    z1 = plate_t + pocket[1];
    o = [pocket[0] - 2 * lip, H - bot_wall - lip + 1];
    translate([-pocket[0]/2, bot_wall, plate_t]) cube([pocket[0], H, pocket[1]]);
    hull() {
        translate([-pocket[0]/2, bot_wall, z1 - 0.01]) cube([pocket[0], H, 0.01]);
        translate([-o[0]/2, bot_wall + lip, z1 + lip]) cube([o[0], H, 0.01]);
    }
    translate([-o[0]/2, bot_wall + lip, z1]) cube([o[0], H, wall_top]);
}

module holder() difference() {
    union() {
        linear_extrude(plate_t) outline2d();
        linear_extrude(wall_top) translate([0, H/2]) rrect([W, H]);
    }
    pocket_cut();
    for (p = hole_pts()) translate([p[0], p[1], 0]) pd_pin_hole(plate_t);
    for (sx = [-1, 1], h = pad_holes) translate([sx * beam_gap/2 + h[0], bar_y + h[1], -1])
        cylinder(d = tx_hole, h = plate_t + 2, $fn = 24);
    // USB slot through the bottom wall, open at the front
    translate([-usb_w/2, -1, plate_t]) cube([usb_w, bot_wall + lip + 2, wall_top]);
    // button windows, both sides, full wall height
    for (sx = [-1, 1]) mirror([sx < 0 ? 1 : 0, 0, 0])
        translate([pocket[0]/2 - lip - 1, bot_wall + btn_win[0], plate_t])
            cube([wall_w + lip + 2, btn_win[1] - btn_win[0], wall_top]);
}

// stand-ins for the picture
module phone_body() translate([-phone[0]/2, bot_wall + 0.5, plate_t])
    linear_extrude(phone[2]) offset(6) offset(-6) square([phone[0], phone[1]]);
module screws() for (sx = [-1, 1], h = [[0, -24], [0, 24], [-8, 0], [8, 0]])
    translate([sx * beam_gap/2 + h[0], bar_y + h[1], plate_t]) {
        cylinder(d = 7, h = 3.5, $fn = 24);                  // 6-32 socket head
        translate([0, 0, -12.7]) cylinder(d = 3.5, h = 12.7, $fn = 16);
        translate([0, 0, -plate_t - 2 - 2.4]) cylinder(d = 9, h = 2.4, $fn = 6);   // nut inside the web
    }

echo(str("phone holder: ", L, " x ", H, " x ", wall_top, "; pocket ", pocket[0], " x ", H - bot_wall, " x ", pocket[1],
         "; pin holes ", len(hole_pts())));

if (part == "assembly") { holder(); %phone_body(); }
if (part == "holder") holder();
if (part == "phone") phone_body();
if (part == "screws") screws();
if (part == "print") rotate([0, 0, 45]) translate([0, -H/2, 0]) holder();
