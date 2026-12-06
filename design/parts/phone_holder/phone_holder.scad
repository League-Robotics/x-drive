// Phone holder for the Moto G Play (Eric, 2026-12-05).
//
// Eric's numbers: phone about 75 wide x 150 high x 12 thick in its case; the USB cable comes
// out of the bottom. LEGO pin holes in the back so it can be pinned on ("the Lego connector
// holes are probably more important"), and bolt holes that fit a TETRIX upright.
//
// v2 (Eric, after v1's arms: "we do not need those arms"): no arms. The back plate lies flat on
// ONE upright, phone upright (portrait). A few of the pin holes down the middle column are
// replaced by 6-32 through-holes on the upright's centreline holes.
//   - Pocket for the phone on a back plate one LEGO cell (7.6) thick, 11 x 20 cells, Part
//     Designer pin holes in the 9 inner columns (the outer ones are under the walls).
//   - Bolt holes: middle column, LEGO rows 7, 9, 11, 13 (16 apart, the TETRIX centreline
//     pitch of the 3.7 holes). With the plate's bottom edge 124.2 up the upright they land on
//     channel holes 184, 200, 216, 232: clear of the shelf brackets (frame.scad 128..176) and
//     the top brackets (240..288), so the nuts inside the channel have room. Socket heads go
//     in from the pocket side into counterbores, below the phone's back; nuts inside the
//     channel, reached through its open side. 6-32 x 3/8 (1/2 also fits).
//   - Phone slides in from the open top. 45 degree lips over the screen edge on the sides and
//     bottom. Bottom wall slot for the USB plug, open at the front. Windows in both side walls
//     for the buttons (positions GUESSED). The part is symmetric.
// Printed back face down (pin-hole cones on the bed; counterbores open upward). No supports.
//
// Frame: X across the phone, Y up, Z out of the robot. Z = 0 is the back face (on the web),
// origin at the bottom edge of the plate, on its centre line.
//
// part = assembly | print | holder | phone | screws
include <../../lib/lego_pd.scad>
part = "assembly";

/* [Eric's numbers] */
phone = [75, 150, 12];     // Eric: width, height, thickness with case

/* [Vendor] */
tx_hole  = 3.8;            // PICK: 6-32 clearance, printed (TETRIX holes are 3.7)

/* [Our picks] */
nx = 11; ny = 20;          // PICK: back plate in LEGO cells, 87.6 x 159.6
bolt_rows = [7, 9, 11, 13];// PICK: LEGO rows in the middle column that become bolt holes
cb_d = 7.6;  cb_h = 4.0;   // PICK: counterbore for a 6-32 socket head (7.0 dia x 3.5)
clr     = 0.75;            // PICK: phone to pocket, per side
lip     = 3;               // PICK: lip over the screen edge, 45 degree underside
lip_top = 1;               // PICK: flat on top of the lip
bot_wall = 4;              // PICK: under the phone
usb_w   = 14;              // PICK: USB plug slot, open at the front (micro USB overmold ~11 wide)
btn_win = [70, 125];       // GUESS: button windows, mm up from the pocket floor
r       = 2;               // PICK: corner radius

plate_t = pd_cell;                                   // 7.6
W = nx * pd_unit - 2 * pd_edge;                      // 87.6
H = ny * pd_unit - 2 * pd_edge;                      // 159.6
pocket  = [phone[0] + 2 * clr, phone[2] + 1];        // 76.5 wide, 13 deep
wall_w  = (W - pocket[0]) / 2;                       // 5.55
wall_top = plate_t + pocket[1] + lip + lip_top;      // 24.6
assert(wall_w >= 4, "side walls too thin");
assert(bot_wall + phone[1] + clr <= H, "phone longer than the pocket");
assert(plate_t - cb_h >= 3, "too little plastic under the screw heads");

function row_y(j) = pd_unit/2 - pd_edge + j * pd_unit;
function col_x(i) = (i - (nx - 1)/2) * pd_unit;
mid = (nx - 1) / 2;
// pin holes: inner columns, rows 1.. (row 0 is under the bottom wall), less the bolt holes
function hole_pts() = [for (i = [1 : nx - 2], j = [1 : ny - 1])
    if (!(i == mid && len(search(j, bolt_rows)) > 0)) [col_x(i), row_y(j)]];
bolt_pts = [for (j = bolt_rows) [0, row_y(j)]];

module rrect(s) offset(r) offset(-r) square(s, center = true);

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
    linear_extrude(wall_top) translate([0, H/2]) rrect([W, H]);
    pocket_cut();
    for (p = hole_pts()) translate([p[0], p[1], 0]) pd_pin_hole(plate_t);
    for (p = bolt_pts) translate([p[0], p[1], 0]) {
        translate([0, 0, -1]) cylinder(d = tx_hole, h = plate_t + 2, $fn = 24);
        translate([0, 0, plate_t - cb_h]) cylinder(d = cb_d, h = cb_h + 1, $fn = 32);
    }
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
module screws() for (p = bolt_pts) translate([p[0], p[1], plate_t - cb_h]) {
    cylinder(d = 7, h = 3.5, $fn = 24);                                   // 6-32 socket head
    translate([0, 0, -9.5]) cylinder(d = 3.5, h = 9.5, $fn = 16);         // 3/8 long
    translate([0, 0, -(plate_t - cb_h) - 2 - 2.4]) cylinder(d = 9, h = 2.4, $fn = 6);   // nut inside the web
}

echo(str("phone holder: ", W, " x ", H, " x ", wall_top, "; pocket ", pocket[0], " x ", H - bot_wall, " x ", pocket[1],
         "; pin holes ", len(hole_pts()), "; bolt holes at y ", [for (p = bolt_pts) p[1]]));

if (part == "assembly") { holder(); %phone_body(); %screws(); }
if (part == "holder") holder();
if (part == "phone") phone_body();
if (part == "screws") screws();
if (part == "print") translate([0, -H/2, 0]) holder();
