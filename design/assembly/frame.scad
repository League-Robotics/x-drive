// Whole robot mock-up: goBILDA chassis, four TETRIX verticals in beam sockets,
// top brackets under two crossbars, shelf brackets carrying one shelf.
// MOCK-UP v2 (2026-11-21), from the "Frame" photos 092436-092516.
//
// Chassis frame: origin on the floor-plane centre of the chassis channels' bottom
// faces; x FORWARD along the two chassis channels, y to the LEFT, z UP.
//
// Chassis as read from the photos (to be confirmed by Eric):
//   - two goBILDA 1120-0011-0288 U-channels (48 x 48 x 288) along x at y = +-rail_y,
//     open side down, web on top (z 45.5..48);
//   - at each end, a goBILDA 1123-0043-0240 flat (43 x 240) across both channels, on
//     top (z 48..50.5) and below (z -2.5..0), overlapping the channel ends;
//   - each wheel arm is a pair of goBILDA 1108-0002-0003 bent plates (8 in all, Eric),
//     top (z 45.5..48) and bottom (z 0..2.5), inner arm along x, tucked under the end
//     flat, whose edge crosses the inner arm's Ø14 hole (Eric, photo 091432);
//   - motor between the two bent plates along the wheel arm, wheel at the arm's end.
// Verticals stand in the beam sockets on the TOP bent plates; open sides face across
// the robot (toward y = 0), so the front pair carries the front crossbar along y.

piece = "all";   // one named piece alone, for the viewer; see the bottom of the file

/* [Measured / vendor CAD] */
v_len    = 288;         // Eric: 11 5/16 in = TETRIX 288 mm
ch_len   = 288;         // goBILDA 1120-0011-0288
ch_h     = 48;
plate_t  = 2.5;         // goBILDA plates
flat_w   = 43;          // 1123-0043-0240
flat_len = 240;
bp_arm   = 33.94;       // 1108-0002-0003: bend Ø14 hole to each arm's Ø14 hole
bp_end   = 20;          //                 arm's Ø14 hole to the arm's end

/* [Guessed] -- from the photos, not measured */
rail_y   = 96;          // GUESS: channel centres +-96 (192 apart; the 240 flat spans both)
overlap  = 19;          // GUESS: how far the end flat laps over the channel end
motor_d  = 37;          // GUESS: Yellow Jacket gearmotor body
motor_len = 130;        // GUESS
wheel_d  = 96;          // GUESS: omni wheel
wheel_w  = 38;          // GUESS
xbar_w = 48; xbar_h = 12;   // GUESS: crossbar placeholder (low-side U)

/* [Our picks] */
top_at   = v_len - 48;  // top brackets: ledge flush with the vertical top
shelf_at = 128;         // shelf bracket height, mock-up pick (16 mm step)
shelf_t  = 3;

/* [Derived] */
z_top    = ch_h;                           // top of channel web = top of top bent plate
hole_x   = ch_len/2 - overlap + flat_w;    // Ø14 hole line = outer edge of the end flat (169)
bend_x   = hole_x + bp_arm;                // bend hole (202.9)
collar   = 40.6;                           // beam_socket.scad outer
v_x      = hole_x + collar/2;              // vertical centre (189.3)
floor_t  = 5;                              // beam_socket.scad foot_t
v_z0     = z_top + floor_t;                // bottom of the verticals
echo(str("verticals at x = +-", v_x, ", y = +-", rail_y, ", bottom z = ", v_z0));
assert(hole_x - bp_end >= ch_len/2, "bent plate's inner arm runs into the channel end");

V = "../vendor/gobilda/stl/";
S = "../viewer/stl_base/";
corners = [["fl", 1, 1], ["fr", 1, -1], ["bl", -1, 1], ["br", -1, -1]];   // name, sx (front +), sy (left +)

// ---- goBILDA parts, re-oriented from their STEP frames ----
module channel_1120() // STEP: x +-24, y 0..288 (length), z -45.5..2.5 (web on top)
    multmatrix([[0, 1, 0, -ch_len/2], [1, 0, 0, 0], [0, 0, 1, 45.5], [0, 0, 0, 1]])
        import(str(V, "1120-0011-0288.stl"));
module flat_1123()    // STEP: x -24..-21.5 (thickness), y 0..240, z -43..0 -> lying flat, 43 along x from 0
    multmatrix([[0, 0, 1, 43], [0, 1, 0, -120], [1, 0, 0, 24], [0, 0, 0, 1]]) import(str(V, "1123-0043-0240.stl"));
module bent_plate()   // STEP: plate in XZ, y 0..2.5; bend hole (0, 21.648), arm hole (31.358, 8.659)
    rotate([0, 0, -22.5]) translate([0, 21.648, 0]) rotate([90, 0, 0]) import(str(V, "1108-0002-0003.stl"));
// local frame of bent_plate(): bend hole at origin, inner arm along +x, wheel arm at +135°.

// Wheel-arm direction for a corner: out and sideways at 45°.
function warm(c) = [c[1] * cos(45), c[2] * sin(45)];
module at_bend(c, z) {
    // inner arm must point back along -sx; wheel arm outward. Mirror when needed (the plate is symmetric).
    translate([c[1] * bend_x, c[2] * rail_y, z]) rotate([0, 0, c[1] > 0 ? 180 : 0])
        if (c[1] * c[2] > 0) mirror([0, 1, 0]) children(); else children();
}

module rails()  for (sy = [-1, 1]) translate([0, sy * rail_y, 0]) channel_1120();
module end_flats(sx, top)
    translate([sx > 0 ? ch_len/2 - overlap : -(ch_len/2 - overlap) - flat_w, 0, top ? z_top : -plate_t])
        flat_1123();
module bent(c, top) at_bend(c, top ? z_top - plate_t : 0) bent_plate();
module motor(c) {
    w = warm(c); e = [c[1] * bend_x, c[2] * rail_y] + w * (bp_arm + bp_end);
    translate([e[0], e[1], ch_h/2]) rotate([0, 0, atan2(w[1], w[0])]) rotate([0, -90, 0])
        cylinder(d = motor_d, h = motor_len, $fn = 48);
}
module wheel(c) {
    w = warm(c); e = [c[1] * bend_x, c[2] * rail_y] + w * (bp_arm + bp_end + 8 + wheel_w/2);
    translate([e[0], e[1], ch_h/2]) rotate([0, 0, atan2(w[1], w[0])]) rotate([0, 90, 0])
        cylinder(d = wheel_d, h = wheel_w, center = true, $fn = 64);
}

// ---- printed parts and the TETRIX frame (part STLs exported as mounted by viewer/build.sh) ----
// channel frame -> chassis: web (+Y) outboard (sy), open side toward y = 0.
module at_vertical(c, z = 0) translate([c[1] * v_x, c[2] * rail_y, v_z0 + z]) rotate([0, 0, c[2] > 0 ? 0 : 180]) children();
function tab_angle(c) = c[1] * c[2] > 0 ? 45 : 135;
module vertical(c)  at_vertical(c) import(str(S, "channel_288.stl"));
module socket(c)    at_vertical(c) import(str(S, "socket_", tab_angle(c), ".stl"));
module top_br(c)    at_vertical(c, top_at) import(str(S, "bracket_plug.stl"));
module shelf_br(c)  at_vertical(c, shelf_at) import(str(S, c[2] > 0 ? "bracket_plug.stl" : "bracket_open_back.stl"));
module crossbar(sx) {   // placeholder low-side U along y, open side down, on the vertical tops
    L = 2 * rail_y + 32 + 2 * 8;
    translate([sx * v_x - xbar_w/2, -L/2, v_z0 + v_len]) difference() {
        cube([xbar_w, L, xbar_h]);
        translate([2.5, -1, -1]) cube([xbar_w - 5, L + 2, xbar_h - 2.5 + 1]);
    }
}
module shelf() {        // on the four shelf ledges (ledges reach 40 in from the open faces)
    translate([-(v_x + 20), -(rail_y - 16), v_z0 + shelf_at + 48]) cube([2 * (v_x + 20), 2 * (rail_y - 16), shelf_t]);
}

module pick(name) if (piece == "all" || piece == name) children();
for (c = corners) {
    pick(str("vertical_", c[0])) vertical(c);
    pick(str("socket_", c[0]))   socket(c);
    pick(str("top_", c[0]))      top_br(c);
    pick(str("shelfbr_", c[0]))  shelf_br(c);
    pick(str("bentT_", c[0]))    bent(c, true);
    pick(str("bentB_", c[0]))    bent(c, false);
    pick(str("motor_", c[0]))    motor(c);
    pick(str("wheel_", c[0]))    wheel(c);
}
pick("rail_left")   translate([0, rail_y, 0]) channel_1120();
pick("rail_right")  translate([0, -rail_y, 0]) channel_1120();
for (sx = [1, -1]) for (top = [true, false])
    pick(str("flat_", sx > 0 ? "front" : "back", top ? "_top" : "_bottom")) end_flats(sx, top);
pick("xbar_front") crossbar(1);
pick("xbar_back")  crossbar(-1);
pick("shelf")      shelf();
