// Switch frame: holds the main power toggle switch on the inner face of the LEFT rail's
// web, at the BACK end, by the battery (photos 20261121-1543*-Model-update.jpg).
// The switch slides in from the open inner end, its threaded bushing goes through the
// end panel and takes its nut on the outside. The four walls run the full depth so they
// cover the spade terminals. It stands 2 mm off the rail's web.
// v3 (2026-11-22): full rail height (48), thicker floor so the screws do not poke into
// the cavity, cavity 1 mm bigger each way, bushing hole Ø13.
// v2 (2026-11-21): the frame sits on the BACK END FLAT (1123, under the rails) and
// screws to it FROM UNDERNEATH: 6-32 screws up through the flat's holes into tapered
// holes in the frame's floor (as on the shelf bracket v2). Flip the robot to reach them.
// (v1 screwed through the rail web from inside the U, where the bent plates, motor
// screws and socket leave no room for a driver. Eric: "There's nowhere, dude.")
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

/* [goBILDA 1123-0048-0240 back flat holes under the frame, from the STEP] */
// [X, Y] in this part's frame (robot x + 71, robot y + 144). Ø4 / Ø4.5 holes and one
// slot (X = 23, along Y from Y = 6 to 14.7: the screw goes anywhere in it).
holes = [[7, 8], [23, 10], [7.24, 32.23], [14.77, 32.23]];

/* [Our picks] */
clr      = 0.8;       // PICK: gap round the switch body (v3: was 0.3, Eric wants 0.5 more each side)
gap      = 2;         // PICK: frame stands this far off the web
web_wall = 2.5;       // PICK
wall     = 2.5;       // PICK: other walls
panel_t  = 3;         // PICK: end panel; leaves 7 mm of bushing for washer + nut
back_room = 4;        // PICK: wall runs this far past the spade tips
bush_clr = 1.0;       // PICK: bushing hole Ø13 (v3: was Ø12.5)
tap_d_face = 3.3;     // 6-32 major diameter at the face (as the shelf bracket)
tap_d_end  = 2.0;     // PICK: at the top of the hole
tap_depth  = 9;       // PICK: up into the floor; leaves ~2 mm of floor above the hole tip
$fn = 48;

cav_w = sw_w + 2*clr;
cav_h = sw_h + 2*clr;
len_  = panel_t + sw_d_all + back_room;           // frame depth along Y
x_cav = gap + web_wall;                             // cavity starts here
x_out = x_cav + cav_w + wall;                       // outer face
z_lo  = 0;                                          // floor sits on the back flat (top at z = 0)
z_hi  = rail_h;                                     // v3: full rail height
sw_cx = x_cav + cav_w/2;                            // switch centre

floor_t = z_hi - wall - cav_h;                      // v3: thick floor fills the rest (10.9)
cav_z   = floor_t;                                  // cavity bottom
assert(z_hi <= rail_h, "frame taller than the rail");
assert(tap_depth < floor_t - 0.5, "screw hole breaks into the switch cavity");
for (h = holes) assert(h[0] - tap_d_face/2 > gap && h[0] + tap_d_face/2 < x_out
                       && h[1] - tap_d_face/2 > 0 && h[1] + tap_d_face/2 < len_, "screw misses the floor");

module frame() difference() {
    translate([gap, 0, z_lo]) cube([x_out - gap, len_, z_hi - z_lo]);
    // switch cavity, open at the inner end
    translate([x_cav, panel_t, cav_z]) cube([cav_w, len_, cav_h]);
    // bushing hole through the panel
    translate([sw_cx, -1, cav_z + cav_h/2]) rotate([-90, 0, 0]) cylinder(d = bush_d + bush_clr, h = panel_t + 2);
    // tapered screw holes up from the bottom
    for (h = holes) translate([h[0], h[1], -0.01]) cylinder(d1 = tap_d_face, d2 = tap_d_end, h = tap_depth);
}

module switch_body() {   // stand-in, for the pictures
    translate([sw_cx - sw_w/2, panel_t, cav_z + clr]) {
        color("saddlebrown") cube([sw_w, sw_d, sw_h]);
        color("silver") for (z = [6, sw_h/2, sw_h - 6]) translate([sw_w/2 - 4, sw_d, z - 0.4]) cube([8, sw_d_all - sw_d, 0.8]);
    }
    color("silver") translate([sw_cx, panel_t, cav_z + cav_h/2]) rotate([90, 0, 0]) {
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
