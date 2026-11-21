// Switch frame: holds the main power toggle switch on the inner face of the LEFT rail's
// web, at the BACK end, by the battery (photos 20261121-1543*-Model-update.jpg).
// The switch slides in from the open inner end, its threaded bushing goes through the
// end panel and takes its nut on the outside. The four walls run the full depth so they
// cover the spade terminals. Pads hold the frame a little off the aluminium.
// The frame screws to the rail with 6-32 screws from inside the U, through the web's
// Ø4 holes, threaded into tapered holes in the plastic (as on the shelf bracket v2).
//
// v1 (2026-11-21).
//
// Frame (local): X from the web's inner face toward the robot's middle, Y from the
// robot's back end into the robot (Y = 0 is the outside face of the panel, flush with
// the rail end), Z up from the rail's underside (rail is 48 tall).

part  = "assembly";   // [assembly, print]
piece = "all";        // [all, frame, switch] one piece alone, for the 3D viewer

/* [Measured (Eric, 2026-11-21)] */
sw_w     = 20;        // M: body width across the top
sw_h     = 33;        // M: body height
sw_d     = 21;        // M: body depth
sw_d_all = 31;        // M: depth including the spade terminals
bush_d   = 12;        // M: threaded bushing (looks like M12)
bush_h   = 10;        // M: threaded section length
rail_h   = 48;        // V: goBILDA 1120 channel

/* [goBILDA 1120 web holes, from the STEP] */
// Ø4 holes 16 mm either side of the web centreline, 8 and 16 mm from the channel end
holes = [for (y = [8, 16]) for (z = [rail_h/2 - 16, rail_h/2 + 16]) [y, z]];

/* [Our picks] */
clr      = 0.3;       // PICK: gap round the switch body
gap      = 2;         // PICK: frame stands this far off the web (pads)
web_wall = 7;         // PICK: wall against the web, thick enough to take the screws
wall     = 2.5;       // PICK: other walls
panel_t  = 3;         // PICK: end panel; leaves 7 mm of bushing for washer + nut
back_room = 4;        // PICK: wall runs this far past the spade tips
bush_clr = 0.5;       // PICK: bushing hole Ø12.5
pad_d    = 9;
tap_d_face = 3.3;     // 6-32 major diameter at the face (as the shelf bracket)
tap_d_end  = 2.0;     // PICK: at the bottom of the hole
tap_depth  = 6;       // PICK: into the web wall (leaves 1 mm to the cavity)
$fn = 48;

cav_w = sw_w + 2*clr;
cav_h = sw_h + 2*clr;
len_  = panel_t + sw_d_all + back_room;           // frame depth along Y
x_cav = gap + web_wall;                             // cavity starts here
x_out = x_cav + cav_w + wall;                       // outer face
z_lo  = rail_h/2 - cav_h/2 - wall;                  // centred top to bottom on the rail
z_hi  = rail_h/2 + cav_h/2 + wall;
sw_cx = x_cav + cav_w/2;                            // switch centre

assert(z_lo > 0 && z_hi < rail_h, "frame taller than the rail");
for (h = holes) assert(h[1] > z_lo + tap_d_face/2 && h[1] < z_hi - tap_d_face/2, "screw misses the web wall");
assert(tap_depth < web_wall - 0.5, "screw hole breaks into the switch cavity");

module frame() difference() {
    union() {
        translate([gap, 0, z_lo]) cube([x_out - gap, len_, z_hi - z_lo]);
        for (h = holes) translate([0, h[0], h[1]]) rotate([0, 90, 0]) cylinder(d = pad_d, h = gap + 0.01);
    }
    // switch cavity, open at the inner end
    translate([x_cav, panel_t, rail_h/2 - cav_h/2]) cube([cav_w, len_, cav_h]);
    // bushing hole through the panel
    translate([sw_cx, -1, rail_h/2]) rotate([-90, 0, 0]) cylinder(d = bush_d + bush_clr, h = panel_t + 2);
    // tapered screw holes from the web side
    for (h = holes) translate([-0.01, h[0], h[1]]) rotate([0, 90, 0])
        cylinder(d1 = tap_d_face, d2 = tap_d_end, h = gap + tap_depth);
}

module switch_body() {   // stand-in, for the pictures
    translate([sw_cx - sw_w/2, panel_t, rail_h/2 - sw_h/2]) {
        color("saddlebrown") cube([sw_w, sw_d, sw_h]);
        color("silver") for (z = [6, sw_h/2, sw_h - 6]) translate([sw_w/2 - 4, sw_d, z - 0.4]) cube([8, sw_d_all - sw_d, 0.8]);
    }
    color("silver") translate([sw_cx, panel_t, rail_h/2]) rotate([90, 0, 0]) {
        cylinder(d = bush_d, h = bush_h);
        translate([0, 0, bush_h]) rotate([12, 0, 0]) cylinder(d1 = 4, d2 = 3, h = 18);
    }
}

if (part == "assembly") {
    if (piece == "all" || piece == "frame") color("limegreen") frame();
    if (piece == "all" || piece == "switch") switch_body();
} else if (part == "print") {
    // panel down on the bed; walls grow up, the open end on top. No supports.
    rotate([90, 0, 0]) frame();
}

echo(str("switch frame ", x_out, " x ", len_, " x ", z_hi - z_lo, " (X across, Y deep, Z tall); z ", z_lo, "..", z_hi));
