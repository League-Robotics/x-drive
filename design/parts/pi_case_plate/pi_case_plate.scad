// Pi case plate: an 11 x 9 LEGO plate that a CanaKit Raspberry Pi 5 case bolts on to
// (Eric, 2026-11-29).
//
// Two M3 screws come down out of the case's two bottom holes, through the plate, into M3 nuts
// held in hex pockets in the plate's BOTTOM face. The rest of the plate is the full grid of
// Part Designer pin holes, so it pins on to the robot's LEGO plates. The case is longer than
// the plate and overhangs it (Eric).
//
// Printed UPSIDE DOWN: the top face (the one the case sits on) on the bed, so the pin holes'
// cone is on that face and the nut pockets open upward. No supports, no ceilings.
//
// Frame: as mounted. Origin at the plate's centre, x along the 11 holes, y along the 9,
// z 0 (bottom, nut side) .. plate_t (top, case side).
//
// part = plate | print | assembly | section
include <../../lib/lego_pd.scad>
part = "assembly";

/* [Eric's numbers] */
nx        = 11;      // Eric: 11 x 9, odd both ways
ny        = 9;
screw_gap = 55;      // Eric: case holes about 55 apart, centre to centre
case_hole = 3.5;     // Eric: case holes about 3.5 dia (not used in the plate; for the record)
stickout  = 6.5;     // Eric: the M3 screw sticks out 6.5 below the case
nut_af    = 5.5;     // Eric: nut "about 5.5"; READ AS across the flats (a standard M3 nut)

/* [Guessed] */
nut_t     = 2.4;     // GUESS: standard M3 nut thickness, not measured
case_size = [97, 68, 30];   // GUESS: stand-in for the case, for the picture only

/* [Our picks] */
screws_along = "x";  // PICK: the two screws lie along the 11-hole direction, on the centre row
m3_d      = 3.4;     // PICK: M3 clearance, printed
nut_clear = 0.3;     // PICK: pocket is this much over the nut, across the flats
floor_t   = 3.6;     // PICK: plastic left between the case and the nut
keep      = 1.0;     // PICK: least wall between a pin hole's counterbore and a nut pocket
plate_r   = 2;       // PICK: corner radius, as the lidar plates

plate_t  = pd_cell;                                  // one cell, 7.6
size     = [nx * pd_unit - 2 * pd_edge, ny * pd_unit - 2 * pd_edge];
pocket_d = plate_t - floor_t;                        // nut pocket depth, from the bottom face
pocket_af = nut_af + nut_clear;
pocket_r = pocket_af / 2 / cos(30);                  // to the hex corners

screws = screws_along == "x" ? [[-screw_gap/2, 0], [screw_gap/2, 0]] : [[0, -screw_gap/2], [0, screw_gap/2]];
grid   = [for (i = [0 : nx - 1], j = [0 : ny - 1]) [(i - (nx - 1)/2) * pd_unit, (j - (ny - 1)/2) * pd_unit]];
function near_screw(p) = min([for (s = screws) norm(p - s)]) < pocket_r + pd_cb_r + keep;
holes  = [for (p = grid) if (!near_screw(p)) p];

thread_in_nut = min(stickout - floor_t, nut_t);      // how much of the nut the screw fills
past_nut      = stickout - floor_t - nut_t;          // screw end beyond the nut
echo(str("pi case plate ", nx, " x ", ny, ": ", size[0], " x ", size[1], " x ", plate_t, ", ",
         len(holes), " pin holes (", len(grid) - len(holes), " left out), screws at ", screws));
echo(str("nut pocket ", pocket_af, " across flats x ", pocket_d, " deep; floor ", floor_t,
         "; nut sits ", pocket_d - nut_t, " below the bottom face; screw fills ", thread_in_nut,
         " of the ", nut_t, " nut and ends ", past_nut, " past it, ", plate_t - stickout, " short of the bottom face"));
assert(thread_in_nut >= nut_t, "screw does not reach right through the nut");
assert(stickout <= plate_t, "screw pokes out of the bottom");
assert(pocket_d >= nut_t, "nut stands proud of the bottom face");
assert(floor_t >= 3, "floor under the case too thin");
for (s = screws) assert(abs(s[0]) + pocket_r + 2 < size[0]/2 && abs(s[1]) + pocket_r + 2 < size[1]/2, "nut pocket too near the edge");

module rsquare2(s, r) offset(r) square([s[0] - 2*r, s[1] - 2*r], center = true);

// as mounted
module pi_case_plate() difference() {
    linear_extrude(plate_t) rsquare2(size, plate_r);
    // pin holes: cone on the top face (the bed face in the print)
    for (p = holes) translate([p[0], p[1], plate_t]) mirror([0, 0, 1]) pd_pin_hole(plate_t);
    for (s = screws) translate([s[0], s[1], 0]) {
        translate([0, 0, -1]) cylinder(d = m3_d, h = plate_t + 2, $fn = 32);
        translate([0, 0, -1]) cylinder(r = pocket_r, h = pocket_d + 1, $fn = 6);   // hex, open at the bottom
    }
}

module m3_nut() color("silver") difference() {
    cylinder(r = nut_af / 2 / cos(30), h = nut_t, $fn = 6);
    translate([0, 0, -1]) cylinder(d = 2.5, h = nut_t + 2, $fn = 24);
}
module m3_screw() color("silver") translate([0, 0, plate_t - stickout]) cylinder(d = 3, h = stickout + 3, $fn = 24);
module case_ghost() color("#888888", 0.35) translate([0, 0, plate_t + case_size[2]/2])
    difference() {
        cube(screws_along == "x" ? case_size : [case_size[1], case_size[0], case_size[2]], center = true);
        for (s = screws) translate([s[0], s[1], 0]) cylinder(d = case_hole, h = 100, center = true, $fn = 24);
    }
module hardware() for (s = screws) translate([s[0], s[1], 0]) {
    translate([0, 0, pocket_d - nut_t]) m3_nut();
    m3_screw();
}

if (part == "plate") pi_case_plate();
else if (part == "print") translate([0, 0, plate_t]) rotate([180, 0, 0]) pi_case_plate();   // top face on the bed
else if (part == "section") {   // cut along the screw row
    difference() {
        union() { color("#3fae4a") pi_case_plate(); hardware(); }
        translate(screws_along == "x" ? [-100, -200, -50] : [0, -100, -50]) cube([200, 200, 100]);
    }
}
else if (part == "assembly") {
    color("#3fae4a") pi_case_plate();
    hardware();
    case_ghost();
}
