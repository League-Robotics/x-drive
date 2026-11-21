// Whole frame mock-up: chassis (context), four TETRIX verticals in beam sockets,
// top brackets under two crossbars, and shelf brackets carrying one shelf.
// MOCK-UP v1 (2026-11-21) for review in the 3D viewer.
//
// Robot frame: origin at the centre of the chassis top-plane the sockets stand on,
// x to the robot's RIGHT, y to the FRONT, z UP. z = 0 is the bottom end of the
// verticals (the socket floors are below it, standing on the chassis).
//
// Every vertical's open side faces across the robot to the opposite vertical, so
// ledges point inward (Eric, 2026-11-21). Channel frame -> robot frame:
//   left verticals:  rotate +90 about z (channel +Y web = robot left)
//   right verticals: rotate -90 about z (channel +Y web = robot right)
//
// The parts themselves are imported from STLs exported as mounted from their own
// files (viewer/build.sh does that first), so the mock-up always shows the real
// part geometry.

piece = "all";   // one named piece alone, for the viewer; see pieces() below

/* [Measured] */
v_len = 288;            // Eric: verticals are 11 5/16 in = TETRIX 288 mm

/* [Guessed] -- not measured yet, mock-up only */
half_x = 134;           // GUESS: vertical centre, left/right of the robot centre
half_y = 134;           // GUESS: vertical centre, front/back of the robot centre
xbar_w = 48;            // GUESS: crossbar = goBILDA 1121 Low-Side U-Channel, 48 wide
xbar_h = 12;            //        x 12 tall (from photo 085928, not confirmed)
chassis_h = 50;         // GUESS: chassis depth under the socket floors
arm_len = 150;          // GUESS: motor arm length along the diagonal
arm_w = 48;             // GUESS: motor arm width (same as the socket tab guess)
wheel_d = 96;           // GUESS: omni wheel diameter
floor_t = 5;            // socket floor thickness (beam_socket.scad foot_t)

/* [Our picks] */
top_at   = v_len - 48;  // top brackets: ledge top flush with the vertical top (240, a 16 mm step)
shelf_at = 128;         // shelf bracket height (a 16 mm step), mock-up pick
shelf_t  = 3;           // shelf plate thickness, mock-up pick

S = "../viewer/stl_base/";

corners = [  // name, sx (+1 right), sy (+1 front)
    ["fl", -1,  1], ["fr", 1,  1], ["bl", -1, -1], ["br", 1, -1]];

module at_corner(sx, sy) translate([sx * half_x, sy * half_y, 0]) rotate([0, 0, sx < 0 ? 90 : -90]) children();

module vertical(c)  at_corner(c[1], c[2]) import(str(S, "channel_288.stl"));
module socket(c)    at_corner(c[1], c[2]) import(str(S, "socket_", c[0], ".stl"));
module top_br(c)    at_corner(c[1], c[2]) translate([0, 0, top_at])   import(str(S, "bracket_plug.stl"));
module shelf_br(c)  at_corner(c[1], c[2]) translate([0, 0, shelf_at])
                        import(str(S, c[1] < 0 ? "bracket_plug.stl" : "bracket_open_back.stl"));

module crossbar(sy) {   // placeholder low-side U, open side down, resting on the vertical tops
    L = 2 * half_x + 32 + 2 * 8;
    translate([-L/2, sy * half_y - xbar_w/2, v_len]) difference() {
        cube([L, xbar_w, xbar_h]);
        translate([-1, 2.5, -1]) cube([L + 2, xbar_w - 5, xbar_h - 2.5 + 1]);
    }
}

module shelf() {        // plate sitting on the four shelf-bracket ledges, between the open faces
    translate([-(half_x - 16), -(half_y + 20), shelf_at + 48]) cube([2 * (half_x - 16), 2 * (half_y + 20), shelf_t]);
}

module chassis() translate([-(half_x + 16), -(half_y + 16), -floor_t - chassis_h])
    cube([2 * (half_x + 16), 2 * (half_y + 16), chassis_h]);

module arm(c) translate([c[1] * half_x, c[2] * half_y, -floor_t - chassis_h])
    rotate([0, 0, atan2(c[2], c[1])]) translate([0, -arm_w/2, 0]) cube([arm_len, arm_w, chassis_h]);

module wheel(c) {
    r = arm_len + 25;
    translate([c[1] * half_x, c[2] * half_y, -floor_t - chassis_h/2]) rotate([0, 0, atan2(c[2], c[1])])
        translate([r, 0, 0]) rotate([0, 90, 0]) cylinder(d = wheel_d, h = 40, center = true, $fn = 64);
}

module pieces() {
    for (c = corners) {
        if (piece == "all" || piece == str("vertical_", c[0])) vertical(c);
        if (piece == "all" || piece == str("socket_", c[0])) socket(c);
        if (piece == "all" || piece == str("top_", c[0])) top_br(c);
        if (piece == "all" || piece == str("shelfbr_", c[0])) shelf_br(c);
        if (piece == "all" || piece == str("arm_", c[0])) arm(c);
        if (piece == "all" || piece == str("wheel_", c[0])) wheel(c);
    }
    if (piece == "all" || piece == "xbar_front") crossbar(1);
    if (piece == "all" || piece == "xbar_back")  crossbar(-1);
    if (piece == "all" || piece == "shelf")      shelf();
    if (piece == "all" || piece == "chassis")    chassis();
}
pieces();
