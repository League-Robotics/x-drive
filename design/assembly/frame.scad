// Whole robot mock-up: goBILDA chassis, four TETRIX verticals in beam sockets,
// top brackets under the aluminium top plate, shelf brackets carrying one shelf.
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
// v7 (2026-11-29): the two placeholder crossbars are replaced by what is really there
//   (photos Top-20261129-1137*-Topplate-mounting): an aluminium top plate on the vertical
//   tops and top-bracket ledges, held by 8 button-head screws drilled with the plate
//   template, and five 11 x 19 LEGO plates on it in a cross, 8 screws through LEGO holes.
//   Positions from the drawing Eric checked (tools/top_plate_svg.py).
// v8 (2026-11-29): the shelf is the top plate's outline with the corners notched for the verticals.
// v9 (2026-11-29, photos Otos-20261129-15*-Otos-mount): the hub is REV's own CAD (REV-31-1153),
//   top up, mini USB facing the front with a plug in it; an OTOS mount (parts/otos_mount) under
//   the front-right bottom bent plate's wheel arm.
// v10 (2026-12-05): phone holder (parts/phone_holder) v2, flat on the front-right vertical's outward
//   web (our pick), 4 x 6-32 on channel holes 184..232, the Moto G Play in it.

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
wheel_d  = 89;  wheel_w   = 38;    // DERIVED, not measured: Eric's 23 from the floor to the bottom bent plate's underside
                                   // (2026-11-29) with the axle at mid rail height gives 2 x (24 - 2.5 + 23) = 89. Width GUESS

/* [Electronics: vendor (V) or GUESSED from the photos] */
hub   = [143, 103, 29.5];   // V: REV-31-1153 STEP 143 x 103 x 29.5. Eric's tape (2026-11-29): about 144 across x 104 deep
usb   = [11, 26, 8];        // GUESS: mini USB plug body sticking out of the hub's front face
usb_c = [-5, 9];            // GUESS (photo 150836): plug centre, x and height above the hub's underside
hub_y = 129 - 103/2;        // GUESS (photo): front edge under the top flat at y = 129
conv  = [67, 70, 30];       // GUESS (photo): finned buck converter HN1802412, no datasheet found
conv_c = [-32.5, -10];      // GUESS (photo): centre, just behind the hub
mak   = [87, 79, 32];       // GUESS (photo): Makita 18 V battery holder (teal)
mak_c = [15, -90];          // GUESS (photo): centre

/* [Our picks] */
top_at   = v_len - 48;  // top brackets: ledge flush with the vertical top
shelf_at = 128;         // shelf bracket height (16 mm step)
shelf_t  = 3.2;         // GUESS: as the top plate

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
// ---- top plate and its LEGO plates (v7) ----
// The drawing's frame (X right, Y up, origin at the centre mark, as photo 113750) turns
// a quarter turn into the robot's: the drawing's top and bottom edges are the robot's
// sides. Which of its left / right edges is the FRONT is not known; the hole pattern is
// the same either way round (it repeats every half turn).
tp      = [308, 273, 3.2];          // PHOTO: plate about 308 across x 273 front to back; thickness GUESS (1/8 in)
z_tp    = v_z0 + v_len;             // on the vertical tops and the top brackets' ledges
tp_u    = 52.3;                     // plate_template.scad: in from the side edge
tp_v    = [6.5, 25.5];              // plate_template.scad: in from the end edge
// NOTE: the verticals are modelled 312.6 across their outsides, the plate reads 308, so these
// screws sit 2.3 mm inboard of the modelled ledge centres. One of the two numbers is off.
tp_alu  = [for (sx = [-1, 1], sy = [-1, 1], v = tp_v) [sx * (tp[0]/2 - tp_u), sy * (tp[1]/2 - v)]];
function d2r(p) = [p[1], -p[0]];    // drawing -> robot
// LEGO screws, in LEGO units from the centre mark, drawing frame
tl_fit  = [for (p = [[-9, 18], [16, 9], [-16, -9], [9, -18]]) d2r(p * lego_u)];   // fitted (photo)
tl_new  = [for (p = [[9, 18], [16, -9], [-16, 9], [-9, -18]]) d2r(p * lego_u)];   // holes there, no screw yet (Eric)
// LEGO plate centres: three in a row front to back (19 units across the robot), one each side (19 along it)
tl_row  = [[0, 11 * lego_u], [0, 0], [0, -11 * lego_u]];
tl_side = [[-15 * lego_u, 0], [15 * lego_u, 0]];
module top_plate() translate([0, 0, z_tp]) difference() {
    translate([-tp[0]/2, -tp[1]/2, 0]) cube(tp);
    for (p = concat(tp_alu, tl_fit, tl_new)) translate([p[0], p[1], -1]) cylinder(d = 4.5, h = tp[2] + 2, $fn = 24);
}
module top_lego(c, turned)   // lego_plate.stl: corner at the origin, 88 along x, 152 along y
    translate([c[0], c[1], z_tp + tp[2]]) rotate([0, 0, turned ? 90 : 0]) translate([-lego[0]/2, -lego[1]/2, 0]) import(str(S, "lego_plate.stl"));
module button_head(len) {   // M4 button head stand-in, underside of the head at z = 0
    cylinder(d = 7.6, h = 1.2, $fn = 32);
    translate([0, 0, 1.2]) cylinder(d1 = 7.6, d2 = 4.5, h = 1, $fn = 32);
    translate([0, 0, -len]) cylinder(d = 4, h = len + 0.01, $fn = 24);
}
module top_screws()  for (p = tp_alu) translate([p[0], p[1], z_tp + tp[2]]) button_head(10);
module tlego_screws(pts) for (p = pts) translate([p[0], p[1], z_tp + tp[2] + lego[2]]) button_head(lego[2] + tp[2] + 2);
// Second shelf (v8, 2026-11-29, Eric): the top plate's outline, out to the edges, with a notch
// at each corner for the vertical and the top plate's two holes per corner (it sits on the same
// bracket). Paper template: tools/shelf_template_pdf.py.
shelf_notch = 33;       // PICK: vertical 32 + 1
z_shelf = v_z0 + shelf_at + 48;    // on the shelf brackets' ledges
module shelf() translate([0, 0, z_shelf]) difference() {
    translate([-tp[0]/2, -tp[1]/2, 0]) cube([tp[0], tp[1], shelf_t]);
    for (sx = [-1, 1], sy = [-1, 1]) translate([sx * tp[0]/2, sy * tp[1]/2, 0])
        cube([2 * shelf_notch, 2 * shelf_notch, 3 * shelf_t], center = true);
    for (p = tp_alu) translate([p[0], p[1], -1]) cylinder(d = 4.5, h = shelf_t + 2, $fn = 24);
}
module shelf_screws() for (p = tp_alu) translate([p[0], p[1], z_shelf + shelf_t]) button_head(10);

// ---- electronics (stand-ins) ----
// REV STEP frame: length along z, width along x, underside at y = 0. Turned so the mini USB (long plain
// side) faces the FRONT and the motor / battery end is on the robot's LEFT (photo 150836, XT30s on the left).
module hub()       translate([0, hub_y, 0]) rotate([0, 0, 180]) multmatrix([[0, 0, 1, 0], [1, 0, 0, 0], [0, 1, 0, 0]])
    import("../vendor/rev/stl/REV-31-1153.stl", convexity = 6);
module hub_usb()   translate([usb_c[0] - usb[0]/2, hub_y + hub[1]/2, usb_c[1] - usb[2]/2]) cube(usb);
// OTOS mount (parts/otos_mount, arm frame: origin under the wheel arm's Ø14 hole, +X toward the wheel)
// under a BOTTOM bent plate. Which corner is OUR PICK (front right), not Eric's.
otos_at = "fr";
module otos(what) for (c = corners) if (c[0] == otos_at)
    at_bend(c, t) rotate([0, 0, 135]) translate([bp_arm, 0, 0]) import(str(S, "otos_", what, ".stl"));
module converter() translate([conv_c[0] - conv[0]/2, conv_c[1] - conv[1]/2, 0]) {
    cube([conv[0], conv[1], conv[2] - 8]);
    for (i = [0 : 9]) translate([0, 2 + i * (conv[1] - 4) / 9 - 1, 0]) cube([conv[0], 2, conv[2]]);   // fins
}
module makita()    translate([mak_c[0] - mak[0]/2, mak_c[1] - mak[1]/2, 0]) cube(mak);
// switch frame: on the left rail web's inner face (x = -(rail_x - ch_w/2)), panel flush with the back end
module at_switch() translate([-(rail_x - ch_w/2), -y_end, 0]) children();   // local X = +x (inward), Y = +y (into the robot)
module switch_frame() at_switch() import(str(S, "switch_frame.stl"));
module switch_body()  at_switch() import(str(S, "switch_body.stl"));

// phone holder v2 (parts/phone_holder frame: X across the phone, Y up, Z out of the robot; Y = 0 is
// the plate's bottom edge). Flat on ONE upright's outward web, bottom edge 124.2 up the channel so the
// bolt holes land on channel holes 184..232. Which upright: OUR PICK, front right.
ph_at = [1, 1];         // PICK: [sx, sy] of the upright
module at_phone() translate([ph_at[0] * (v_x + 16), ph_at[1] * arm_y, v_z0 + 124.2])
    mirror([ph_at[0] > 0 ? 0 : 1, 0, 0]) multmatrix([[0, 0, 1, 0], [1, 0, 0, 0], [0, 1, 0, 0]]) children();
module phone_holder(what) at_phone() import(str(S, "phone_", what, ".stl"));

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
pick("hub_usb")     hub_usb();
pick("otos_mount")  otos("mount");
pick("otos_board")  otos("board");
pick("otos_hw")     otos("hardware");
pick("converter")   converter();
pick("makita")      makita();
pick("switch_frame") switch_frame();
pick("switch")      switch_body();
pick("top_plate")    top_plate();
pick("top_screws")   top_screws();
pick("tlego_front")  top_lego(tl_row[0], true);
pick("tlego_centre") top_lego(tl_row[1], true);
pick("tlego_back")   top_lego(tl_row[2], true);
pick("tlego_left")   top_lego(tl_side[0], false);
pick("tlego_right")  top_lego(tl_side[1], false);
pick("tlego_screws_fitted") tlego_screws(tl_fit);
pick("tlego_screws_new")    tlego_screws(tl_new);
pick("shelf")       shelf();
pick("shelf_screws") shelf_screws();
pick("phone_holder") phone_holder("holder");
pick("phone")        phone_holder("phone");
pick("phone_screws") phone_holder("screws");
