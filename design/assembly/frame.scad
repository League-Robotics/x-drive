// Whole robot mock-up: goBILDA chassis, four TETRIX verticals in beam sockets,
// top brackets under two crossbars, shelf brackets carrying one shelf.
// MOCK-UP v3 (2026-11-21), built to the chassis drawing v2 that Eric approved
// (tools/chassis_plan_svg.py -> scratch/chassis/plan.svg).
//
// Robot frame: origin at the chassis centre on the underside of the rails;
// x to the RIGHT (across), y FORWARD (along the rails), z UP.
//
// Chassis (Eric's measurements M, vendor CAD V):
//   - two goBILDA 1120-0011-0288 U-channels along y, 288 long (M), 238 across their
//     outsides (M), open sides facing OUT (photo 093435): web vertical on the inner side,
//     flanges top and bottom;
//   - goBILDA 1123-0048-0240 flats (240 x 48, M) across the ends, flush with the rail
//     ends -> beam centres 240 front to back (M). FRONT: one on top of the rails and one
//     under them, the control hub between them. BACK: one only, UNDER the rails
//     (Eric, 2026-11-21, photos 1543*-Model-update);
//   - eight goBILDA 1108-0002-0003 bent plates: at each corner one inside the rail under
//     its top flange, one on its bottom flange; inner arm along x, centred under the flat,
//     its Ø14 hole on the flat's end edge; wheel arm out at 45°;
//   - the socket foot steps up over what lies on the top bent plate's inner end: FRONT
//     rail flange + flat = 5 mm; BACK rail flange only = 2.5 mm (Eric).
// Electronics (v4, 2026-11-21, placed from the top-view photo 154312, scaled off the rails):
//   control/expansion hub at the front between the flats; buck converter behind it on the
//   left; Makita battery holder at the back; power switch in its printed frame on the
//   left rail's web at the back end.
// LEGO deck (v5, 2026-11-22): a second 1123 flat on top of the rails near the middle,
//   its back edge 152 (19 LEGO units) behind the front edge of the top front flat; two
//   11 x 19 LEGO Technic plates side by side on the two top flats, front edge flush with
//   the robot's front.
// v6 (2026-11-22): the LEGO plates pin on to four printed adapters (lego_adapter.scad,
//   one unit thick) bolted to the two top flats with M4 cap screws.

piece = "all";   // one named piece alone, for the viewer; see the bottom of the file

/* [Measured (Eric) / vendor CAD] */
v_len    = 288;         // M: verticals 11 5/16 in = TETRIX 288
ch_len   = 288;         // M + V: 1120-0011-0288
ch_w     = 48;          // V
outer    = 238;         // M: outside faces of the two rails
flat_len = 240;         // V
flat_w   = 48;          // M: 1123-0048-0240
t        = 2.5;         // V: goBILDA plate / channel wall
bp_arm   = 33.94;       // V: 1108 bend hole to each arm's Ø14 hole
bp_end   = 20;          // V: arm's Ø14 hole to the arm's end
collar   = 40.6;        // beam_socket.scad outer
floor_t  = 5;           // beam_socket.scad foot_t

/* [Guessed] */
motor_d  = 37;  motor_len = 130;   // GUESS: Yellow Jacket stand-in
wheel_d  = 96;  wheel_w   = 38;    // GUESS: omni wheel stand-in
xbar_w = 48; xbar_h = 12;          // GUESS: crossbar placeholder

/* [Electronics: vendor (V) or GUESSED from the photos] */
hub   = [143, 103, 29.5];   // V: REV-31-1153 drawing 143 x 103; thickness from the product brief
hub_y = 129 - 103/2;        // GUESS (photo): front edge under the top flat at y = 129
conv  = [67, 70, 30];       // GUESS (photo): finned buck converter HN1802412, no datasheet found
conv_c = [-32.5, -10];      // GUESS (photo): centre, just behind the hub
mak   = [87, 79, 32];       // GUESS (photo): Makita 18 V battery holder (teal)
mak_c = [15, -90];          // GUESS (photo): centre

/* [Our picks] */
top_at   = v_len - 48;  // top brackets: ledge flush with the vertical top
shelf_at = 128;         // shelf bracket height (16 mm step)
shelf_t  = 3;

/* [Derived] */
rail_x   = outer/2 - ch_w/2;       // 95
y_end    = ch_len/2;               // 144
arm_y    = y_end - flat_w/2;       // 120: inner arm centred under the flat
hole_x   = flat_len/2;             // 120: flat's end edge = inner arm's Ø14 hole
bend_x   = hole_x + bp_arm;        // 153.94
v_x      = hole_x + collar/2;      // 140.3: beam centre across
z_flange = ch_w;                   // 48: top of the rails
z_bp_top = z_flange - t;           // 45.5: top of the top bent plate (under the flange)
v_z0     = z_bp_top + floor_t;     // 50.5: bottom end of the verticals
assert(abs(2 * arm_y - 240) < 0.01, "beam centres front to back must be Eric's 240");
echo(str("beam centres: x +-", v_x, ", y +-", arm_y, "; verticals from z = ", v_z0));

V = "../vendor/gobilda/stl/";
S = "../viewer/stl_base/";
// name, sx (+1 right), sy (+1 front)
corners = [["fl", -1, 1], ["fr", 1, 1], ["bl", -1, -1], ["br", 1, -1]];

// ---- goBILDA parts from their STEP frames ----
module rail(sx)   // STEP: x +-24, y 0..288, z -45.5..2.5 (web on top, flanges down)
    // rotate so the web is vertical on the inner side and the open side faces out
    mirror([sx > 0 ? 1 : 0, 0, 0])
        translate([-(rail_x + ch_w/2) + 45.5, -y_end, ch_w/2]) rotate([0, 90, 0]) import(str(V, "1120-0011-0288.stl"));
lego_u  = 8;                        // V: LEGO pitch
lego    = [11 * lego_u, 19 * lego_u, 7.8];   // 88 x 152; thickness GUESS (lego_plate.scad)
mid_back = y_end - 19 * lego_u;     // -8: back edge of the middle flat (Eric: 19 units)
module flat_mid() translate([0, mid_back + flat_w - y_end, 0]) flat(1);   // same as the top front flat, slid back
adapt_t = 8;                        // lego_adapter.scad thick
// printed LEGO adapters, bolted to the top flats; the left ones are the same part turned 180
module lego_adapter(sx, y0)   // y0: the flat's back edge
    translate([0, y0 + (sx > 0 ? 0 : flat_w), z_flange + t]) rotate([0, 0, sx > 0 ? 0 : 180]) import(str(S, "lego_adapter.stl"));
module lego_plate(sx) translate([sx > 0 ? 0 : -lego[0], y_end - lego[1], z_flange + t + adapt_t]) import(str(S, "lego_plate.stl"));
module flat(sy, z0 = z_flange)   // STEP: x -24..-21.5 (thickness), y 0..240 (length), z -45.5..2.5 (width)
    // (fixed 2026-11-21: the width runs -45.5..2.5, not -48..0; the flats sat 2.5 mm off the rail ends)
    multmatrix([[0, 1, 0, -flat_len/2], [0, 0, 1, (sy > 0 ? y_end : -y_end + flat_w) - 2.5], [1, 0, 0, z0 + 24], [0, 0, 0, 1]])
        import(str(V, "1123-0048-0240.stl"));
module bent_plate()   // STEP: plate in XZ; bend hole (0, 21.648); arm hole (31.358, 8.659)
    rotate([0, 0, -22.5]) translate([0, 21.648, 0]) rotate([90, 0, 0]) import(str(V, "1108-0002-0003.stl"));
// bent_plate(): bend hole at origin, inner arm +x, wheel arm +135°, plate z 0..2.5.
module at_bend(c, z) {
    sx = c[1]; sy = c[2];
    translate([sx * bend_x, sy * arm_y, z])
        if (sx > 0) rotate([0, 0, 180]) { if (sy > 0) mirror([0, 1, 0]) children(); else children(); }
        else { if (sy > 0) children(); else mirror([0, 1, 0]) children(); }
}
function warm(c) = [c[1] * cos(45), c[2] * sin(45)];
module motor(c) {
    w = warm(c); e = [c[1] * bend_x, c[2] * arm_y] + w * (bp_arm + bp_end);
    translate([e[0], e[1], ch_w/2]) rotate([0, 0, atan2(w[1], w[0])]) rotate([0, -90, 0])
        cylinder(d = motor_d, h = motor_len, $fn = 48);
}
module wheel(c) {
    w = warm(c); e = [c[1] * bend_x, c[2] * arm_y] + w * (bp_arm + bp_end + 8 + wheel_w/2);
    translate([e[0], e[1], ch_w/2]) rotate([0, 0, atan2(w[1], w[0])]) rotate([0, 90, 0])
        cylinder(d = wheel_d, h = wheel_w, center = true, $fn = 64);
}

// ---- printed parts and the TETRIX frame (exported as mounted by viewer/build.sh) ----
// channel frame -> robot: web (+Y) faces out (sx); open side faces the robot's middle.
module at_vertical(c, z = 0) translate([c[1] * v_x, c[2] * arm_y, v_z0 + z]) rotate([0, 0, c[1] > 0 ? -90 : 90]) children();
function tab_angle(c) = c[1] * c[2] > 0 ? 135 : 45;
module vertical(c)  at_vertical(c) import(str(S, "channel_288.stl"));
// front sockets step 5 (rail flange + flat), back ones 2.5 (rail flange only)
module socket(c)    at_vertical(c) import(str(S, "socket_", tab_angle(c), c[2] > 0 ? "" : "_s25", ".stl"));
module top_br(c)    at_vertical(c, top_at) import(str(S, "bracket_plug.stl"));
module shelf_br(c)  at_vertical(c, shelf_at) import(str(S, "bracket_plug.stl"));   // all plug v2, tapped 6-32 (Eric, 2026-11-21)
module crossbar(sy) {   // placeholder low-side U along x, open side down, on the vertical tops
    L = 2 * v_x + 32 + 2 * 8;
    translate([-L/2, sy * arm_y - xbar_w/2, v_z0 + v_len]) difference() {
        cube([L, xbar_w, xbar_h]);
        translate([-1, 2.5, -1]) cube([L + 2, xbar_w - 5, xbar_h - 2.5 + 1]);
    }
}
module shelf()          // on the four shelf ledges, between the verticals' open faces
    translate([-(v_x - 16), -(arm_y + 20), v_z0 + shelf_at + 48]) cube([2 * (v_x - 16), 2 * (arm_y + 20), shelf_t]);

// ---- electronics (stand-ins) ----
module hub()       translate([-hub[0]/2, hub_y - hub[1]/2, 0]) cube(hub);
module converter() translate([conv_c[0] - conv[0]/2, conv_c[1] - conv[1]/2, 0]) {
    cube([conv[0], conv[1], conv[2] - 8]);
    for (i = [0 : 9]) translate([0, 2 + i * (conv[1] - 4) / 9 - 1, 0]) cube([conv[0], 2, conv[2]]);   // fins
}
module makita()    translate([mak_c[0] - mak[0]/2, mak_c[1] - mak[1]/2, 0]) cube(mak);
// switch frame: on the left rail web's inner face (x = -(rail_x - ch_w/2)), panel flush with the back end
module at_switch() translate([-(rail_x - ch_w/2), -y_end, 0]) children();   // local X = +x (inward), Y = +y (into the robot)
module switch_frame() at_switch() import(str(S, "switch_frame.stl"));
module switch_body()  at_switch() import(str(S, "switch_body.stl"));

module pick(name) if (piece == "all" || piece == name) children();
for (c = corners) {
    pick(str("vertical_", c[0])) vertical(c);
    pick(str("socket_", c[0]))   socket(c);
    pick(str("top_", c[0]))      top_br(c);
    pick(str("shelfbr_", c[0]))  shelf_br(c);
    pick(str("bentT_", c[0]))    at_bend(c, z_bp_top - t) bent_plate();
    pick(str("bentB_", c[0]))    at_bend(c, t) bent_plate();
    pick(str("motor_", c[0]))    motor(c);
    pick(str("wheel_", c[0]))    wheel(c);
}
pick("rail_left")   rail(-1);
pick("rail_right")  rail(1);
pick("flat_front")  flat(1);
pick("flat_front_bottom") flat(1, -t);
pick("flat_back")   flat(-1, -t);
pick("flat_mid")    flat_mid();
pick("adapt_fl")    lego_adapter(-1, y_end - flat_w);
pick("adapt_fr")    lego_adapter(1, y_end - flat_w);
pick("adapt_ml")    lego_adapter(-1, mid_back);
pick("adapt_mr")    lego_adapter(1, mid_back);
pick("lego_left")   lego_plate(-1);
pick("lego_right")  lego_plate(1);
pick("hub")         hub();
pick("converter")   converter();
pick("makita")      makita();
pick("switch_frame") switch_frame();
pick("switch")      switch_body();
pick("xbar_front")  crossbar(1);
pick("xbar_back")   crossbar(-1);
pick("shelf")       shelf();
