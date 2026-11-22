// LEGO adapter: a printed 11 x 6 unit strip that bolts down onto a goBILDA 1123 end flat
// (M4 cap heads sunk below its top face) and carries LEGO Technic pin holes on top, so an
// 11 x 19 LEGO Technic plate pins on to it (Eric, 2026-11-22).
// Four identical pieces: one per LEGO plate on each of the two top flats (front and
// middle). The left ones are the same part turned 180 degrees.
//
// Frame: x across the robot from the robot's centreline outward (0..88), y along the
// robot from the flat's back edge (0..48), z up from the flat's top face.
//
// The LEGO holes (8 mm pitch, 4 in from the plate edges) sit 4 mm off the goBILDA 8 mm
// hole grid in both directions, so each bolt lands in the middle of four LEGO holes;
// those four are left out.

/* [LEGO, matching the 11 x 19 plate above (lego_plate.scad)] */
pitch   = 8;        // V
nx      = 11;       // V: across, as the plate
ny      = 6;        // V: 48 / 8, the flat's width
play    = 0.1;      // V: faces 0.1 inside the grid
hole_d  = 4.9;      // PICK: 4.8 LEGO hole, a little open for printing
cb_d    = 6.2;      // V: Technic hole counterbore for the pin's collar
cb_h    = 0.8;      // V

/* [goBILDA 1123 flat holes, from the STEP (robot frame: x from the centreline, y from the flat's back edge)] */
bolts = [[8, 8], [8, 40], [56, 8], [56, 40]];   // Ø4 holes; all inboard of the rail web (x = 71) so the nut fits under

/* [M4 socket head cap screw] */
bolt_d  = 4.5;      // PICK: clearance
head_d  = 7.6;      // V 7.0 + clearance
head_h  = 4.4;      // V 4.0 + 0.4: head sits below the top face

/* [Our picks] */
thick   = 8;        // PICK: one LEGO unit; the pin's half is 7.8 long
keep    = 1.0;      // PICK: least wall between a LEGO hole and a bolt counterbore
$fn = 40;

function near_bolt(p) = min([for (b = bolts) norm(p - b)]) < head_d/2 + hole_d/2 + keep;
lego_holes = [for (i = [0 : nx - 1], j = [0 : ny - 1]) let(p = [pitch/2 + i * pitch, pitch/2 + j * pitch]) if (!near_bolt(p)) p];

assert(thick - head_h >= 3, "too little under the head");
for (b = bolts) assert(b[0] + 4 < 71 - 0, "nut runs into the rail web");

module adapter() difference() {
    translate([play, play, 0]) cube([nx * pitch - 2*play, ny * pitch - 2*play, thick]);
    for (p = lego_holes) translate([p[0], p[1], 0]) {
        translate([0, 0, -1]) cylinder(d = hole_d, h = thick + 2);
        translate([0, 0, thick - cb_h]) cylinder(d = cb_d, h = 1);
    }
    for (b = bolts) translate([b[0], b[1], 0]) {
        translate([0, 0, -1]) cylinder(d = bolt_d, h = thick + 2);
        translate([0, 0, thick - head_h]) cylinder(d = head_d, h = head_h + 1);
    }
}

adapter();   // prints as it sits: bottom on the bed, no supports
echo(str("lego adapter ", nx * pitch, " x ", ny * pitch, " x ", thick, ": ", len(lego_holes), " pin holes, ", len(bolts), " M4"));
