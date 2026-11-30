// OTOS mount: hangs a SparkFun Optical Tracking Odometry Sensor (OTOS) face down under a
// BOTTOM bent plate (goBILDA 1108-0002-0003), on the wheel arm, right behind the wheel
// (Eric, 2026-11-29; photos Otos-20261129-15*-Otos-mount).
//
// A thin slab against the underside of the bent plate, held by four M4 screws that come DOWN
// through the wheel arm's four bend-side corner holes (heads on top of the plate, beside the
// motor) into plain M4 nuts held in hex pockets under the slab (Eric, 2026-11-29: nuts on the
// bottom, so the screws come out and the board can be riveted on before the mount is fitted).
// Four posts stand down off the slab. Each is a shoulder the board rests on, then a
// thin pin that goes through the board's hole and 3 past it; the pin's end is melted down like
// a rivet (Eric, 2026-11-29: plastic rivets, no screws). Sensor down, Qwiic connectors up in the
// gap between the board and the slab. The slab is only 1 thick (Eric: don't waste height), so two
// low ribs run along it between the posts (our addition).
//
// The same part fits any of the four bottom bent plates (it is symmetric about the arm).
//
// Printed with the plate face on the bed, posts up: flat face down, no ceilings, no supports.
//
// Frame ("arm frame"): origin on the UNDERSIDE of the bent plate at the centre of the wheel
// arm's Ø14 hole; +X along the arm toward the wheel, Y across the arm, Z up. The part is all
// below z = 0. The floor is at z = -plate_to_floor.
//
// part = mount | print | assembly | section     (show = all | mount | board | hardware)
include <../../lib/gobilda_1108.scad>
part = "assembly";
show = "all";

/* [Eric's numbers] */
hole_d      = 3.5;    // Eric: board holes 3.5 dia
hole_pitch  = 20;     // Eric: 20 apart on centre
board_t     = 1.5;    // Eric: board 1.5 thick
lens_h      = 1.5;    // Eric: the optical lens stands 1.5 off the board (floor side)
conn_h      = 3.1;    // Eric: the Qwiic connectors stand 3.1 off the board (other side)
board       = 26;     // Eric (2026-11-29): the board is exactly 26 x 26
min_floor   = 10;     // Eric: sensor at least 10 above the floor
slab_t      = 1.0;    // Eric: "maybe 1 mm" of printed material under the bent plate, not 4
pin_len     = 4.5;    // Eric: pin 4.5 long = 1.5 through the board + 3 past it, melted down

plate_to_floor = 23;  // Eric (2026-11-29): floor to the underside of the bottom bent plate

/* [Guessed] */
max_floor   = 27;        // GUESS: SparkFun's stated working range is 10 to 27 above the floor; check the hookup guide
m4_head     = [7.6, 2.2];   // GUESS: M4 button head, dia x height (as on the top plate)
nut         = [7.0, 3.0];   // across flats GUESS; thickness 3 (Eric, 2026-11-29). The pocket is 1 deeper than the nut, but a washer
                            // (9 dia) does not fit in a hex pocket: washers go under the screw heads on top of the plate
motor_d     = 37;        // GUESS (frame.scad): motor stand-in, axis 24 above the rails' underside

/* [Our picks] */
gap         = 4.0;    // Eric (2026-11-29): shoulders 4 high (at least 3 for the connectors; 4 leaves room at the nuts)
pin_d       = 2.8;    // PICK: Eric: "somewhat less than 3", in the board's 3.5 holes
rib         = [3, 2]; // PICK (not asked for): rib width x height under the slab, along each row of posts
turn        = 0;      // Eric (2026-11-29): square to the bent plate, so 45 to the robot body; only the angle has to be known
post_d      = 6;      // PICK: shoulder under each board hole (Eric: larger than 3)
m4_d        = 4.5;    // PICK: M4 clearance, printed
nut_clear   = 0.2;    // PICK: pocket this much over the nut, across flats
relief      = 1.1;    // Eric (2026-11-29): take the whole part of each nut block that is over the board down 1.1
relief_xy   = 0.3;    // PICK: the relief reaches this far past the board's edge
pad_r       = 5.5;    // PICK: slab and nut-block radius round each M4 screw; 1.5 past the plate's edge, for the pocket wall
board_r     = 4.0;    // PICK: slab radius round each post (keeps 4.5 off the motor screws' ends)
bolt_s      = [-16, -8];  // PICK: M4 screws in the wheel arm's holes 16 and 8 on the bend side of the Ø14 hole,
bolt_y      = 16;     //       16 either side of the arm's centre line (lib: bp_wheel_holes, all four).
                      //       Eric 2026-11-29: at least three screws; the -16 pair is free (Eric), the -8 pair not confirmed
sensor_x    = -12;    // PICK: sensor this far along the arm from the Ø14 hole: 12 back from the wheel (Eric: move it
                      //       back, less cantilever), midway between the two screw rows, so nothing overhangs

/* [Derived] */
z_btop   = -(slab_t + gap);                     // board's connector-side face = shoulder ends
z_board  = z_btop - board_t;                    // board's floor-side face
z_lens   = z_board - lens_h;                    // lens face
lens_floor = plate_to_floor + z_lens;           // lens above the floor
bolts    = [for (s = bolt_s, y = [-bolt_y, bolt_y]) [s, y]];
posts    = [for (a = [45, 135, 225, 315]) [sensor_x, 0] + hole_pitch / sqrt(2) * [cos(a + turn), sin(a + turn)]];
x_lo     = sensor_x - hole_pitch/2 - board_r;   // slab's bend-side edge
echo(str("OTOS mount: slab ", slab_t, " thick, shoulders ", gap, " long, pins ", pin_d, " dia x ", pin_len, " (", pin_len - board_t, " past the board), overall ", slab_t + gap + pin_len, " before melting"));
echo(str("lens ", lens_floor, " above the floor (plate ", plate_to_floor, " above it, Eric); board top face ", -z_btop, " under the plate"));
echo(str("pin ends before melting: ", plate_to_floor + z_btop - pin_len, " above the floor"));
assert(lens_floor >= min_floor && lens_floor <= max_floor, "lens outside the sensor's working range");
assert(gap >= conn_h + 0.3 && gap >= 3, "no room for the connectors");
assert(pin_d < hole_d - 0.4 && post_d > hole_d + 1.5, "pin must pass the board hole and the shoulder must not");
assert(rib[1] <= gap - 1.2, "rib too close to the parts on the board");
// the two M4 screws are real holes in the plate: check against the vendor hole list (bend frame)
function arm2bend(p) = let (s = p[0] + bp_arm) [(-s - p[1]) / sqrt(2), (s - p[1]) / sqrt(2)];
for (b = bolts) assert(min([for (h = bp_all_holes) norm(arm2bend(b) - h)]) < 0.05, "M4 screw is not on a plate hole");
// screw heads on top of the plate must clear the motor (axis over the arm's centre line)
head_room = 24 - sqrt(pow(motor_d/2, 2) - pow(bolt_y, 2)) - 2 * bp_t;
echo(str("room for the M4 head between the plate and the motor: ", head_room, " (button head ", m4_head[1], ")"));
assert(head_room > m4_head[1] + 3, "M4 head would foul the motor");
// nuts: in hex pockets under the slab, between the slab and the board's top face
pocket_af = nut[0] + nut_clear;
pocket_r  = pocket_af / 2 / cos(30);
echo(str("nut pocket ", pocket_af, " across flats x ", gap, " deep for a ", nut[1], " nut; ", abs(bolt_s[1] - bolt_s[0]) - pocket_af,
         " wall between the two pockets; the board covers ", board/2 - (bolt_y - pocket_r), " of each pocket, so the nuts cannot fall out"));
assert(nut[1] <= gap, "nut stands below the block: it would hit the board");
echo(str("nut blocks stop ", relief, " above the board; pocket walls are full height for ", gap - relief, " of the ", nut[1], " nut; nut underside ", gap - nut[1], " above the board"));
assert(gap - relief >= nut[1] - 0.5, "relief leaves too little pocket wall round the nut");
assert(abs(bolt_s[1] - bolt_s[0]) - pocket_af >= 0.7, "pockets run into each other");
assert(pad_r - pocket_r >= 1.2, "pocket wall too thin");
for (b = bolts, p = posts) assert(norm(b - p) > pocket_r + pin_d/2 + 1, "nut pocket too near a rivet pin");
m4_len = 8;                                     // PICK: M4 x 8
echo(str("M4 x ", m4_len, ": ", m4_len - bp_t - slab_t - nut[1], " past the nut, ends ", m4_len - bp_t, " under the plate, ", bolt_y - 2 - board/2, " outside the board's edge"));
assert(m4_len - bp_t - slab_t >= nut[1], "screw too short for the nut");

// the motor's two screws stick down through the arm's wheel-end corner holes: keep the slab off them
for (m = [[16, -16], [16, 16]], p = posts) assert(norm(m - p) - board_r > 4, "slab too near a motor screw");
eps = 0.01;
module outline2d() hull() {
    for (b = bolts) translate(b) circle(r = pad_r, $fn = 48);
    for (p = posts) translate(p) circle(r = board_r, $fn = 48);
}
module otos_mount() difference() {
    union() {
        translate([0, 0, -slab_t]) linear_extrude(slab_t) outline2d();
        for (p = posts) translate([p[0], p[1], 0]) {
            translate([0, 0, z_btop]) cylinder(d = post_d, h = gap + eps, $fn = 48);                 // shoulder
            translate([0, 0, z_btop - pin_len]) cylinder(d = pin_d, h = pin_len + eps, $fn = 32);    // rivet pin
        }
        // ribs along the arm, one under each row of posts, from the screw line to the far posts
        for (y = [-1, 1]) translate([x_lo + 1, y * hole_pitch/2 - rib[0]/2, -slab_t - rib[1]])
            cube([sensor_x + hole_pitch/2 - (x_lo + 1), rib[0], rib[1] + eps]);
        // nut block each side: as tall as the shoulders, so it ends at the board's top face
        // ... except over the board, where it stops `relief` short: resistors up to 1 high sit on the
        // board there, just inboard of the pockets' inner corners (Eric, 2026-11-29, after the v4 print)
        difference() {
            for (y = [-1, 1]) translate([0, 0, z_btop]) linear_extrude(gap + eps) hull()
                for (s = bolt_s) translate([s, y * bolt_y]) circle(r = pad_r, $fn = 48);
            translate([sensor_x, 0, z_btop - eps]) rotate([0, 0, turn]) linear_extrude(relief + eps)
                square(board + 2 * relief_xy, center = true);
        }
    }
    for (b = bolts) translate([b[0], b[1], 0]) {
        translate([0, 0, -slab_t - gap - 1]) cylinder(d = m4_d, h = slab_t + gap + 2, $fn = 32);
        // hex pocket, open downward (upward on the printer), flats toward the next pocket
        translate([0, 0, z_btop - 1]) rotate([0, 0, 30]) cylinder(d = pocket_af / cos(30), h = gap + 1, $fn = 6);
    }
}

// ---- stand-ins for the pictures ----
module otos_board() translate([sensor_x, 0, 0]) rotate([0, 0, turn]) {
    color("#c8102e") translate([0, 0, z_board]) linear_extrude(board_t) difference() {
        square(board, center = true);
        for (x = [-1, 1], y = [-1, 1]) translate([x, y] * hole_pitch/2) circle(d = hole_d, $fn = 24);
    }
    color("#222") translate([-2.5, -2.5, z_lens]) cube([5, 5, lens_h]);                              // sensor + lens
    color("#222") for (x = [-1, 1]) translate([x * (board/2 - 2.4) - 2.4, -3, z_btop]) cube([4.8, 6, conn_h]);   // Qwiic, facing along the arm (OUR PICK: clear of the ribs)
}
// Eric's red dots (2026-11-29): surface-mount resistors on the board's connector face, up to 1 high. They are on
// ONE edge only; all four spots are drawn because the board can go on either way round. Positions read off his
// marked-up screenshot, about +-5 along the arm and 10.7 from the centre line: APPROXIMATE.
res_at = [5, 10.7];
module resistors() translate([sensor_x, 0, 0]) rotate([0, 0, turn]) for (x = [-1, 1], y = [-1, 1])
    translate([x * res_at[0] - 0.8, y * res_at[1] - 0.4, z_btop]) cube([1.6, 0.8, 1.0]);
module screws() color("silver") for (b = bolts) translate([b[0], b[1], 0]) {
    translate([0, 0, bp_t]) cylinder(d = m4_head[0], h = m4_head[1], $fn = 32);                      // head on top of the plate
    translate([0, 0, bp_t - m4_len]) cylinder(d = 4, h = m4_len, $fn = 24);
}
module nuts() color("silver") for (b = bolts) translate([b[0], b[1], -slab_t - nut[1]]) rotate([0, 0, 30]) difference() {
    cylinder(d = nut[0] / cos(30), h = nut[1], $fn = 6);                                             // nut in its pocket
    translate([0, 0, -1]) cylinder(d = 4.2, h = nut[1] + 2, $fn = 24);
}
module hardware() { screws(); nuts(); }
module plate_piece() rotate([0, 0, -135]) translate([-bp_arm * cos(135), -bp_arm * sin(135), 0]) linear_extrude(bp_t) difference() {
    polygon(bp_outline);
    for (h = bp_all_holes) translate(h) circle(d = norm(h) < 0.1 || abs(norm(h) - bp_arm) < 0.1 ? 14 : 4, $fn = 24);
}
// the bent plate in the arm frame (lib is in the bend frame)
module plate_ghost() color("#c9ced3", 0.55) rotate([0, 0, -135])
    translate([-bp_arm * cos(135), -bp_arm * sin(135), 0]) linear_extrude(bp_t) difference() {
        polygon(bp_outline);
        for (h = bp_all_holes) translate(h) circle(d = norm(h) < 0.1 || abs(norm(h) - bp_arm) < 0.1 ? 14 : 4, $fn = 24);
    }
module floor_ghost() color("#b98a52", 0.5) translate([-45, -35, -plate_to_floor - 1]) cube([90, 70, 1]);

if (part == "mount") otos_mount();
else if (part == "print") rotate([180, 0, 0]) otos_mount();          // plate face on the bed, posts up
else if (part == "section") difference() {
    union() { color("#f2c230") otos_mount(); otos_board(); hardware(); plate_ghost(); }
    rotate([0, 0, turn + 45]) translate([-100, -200, -50]) cube([200, 200, 100]);
}
else if (part == "flipped") rotate([180, 0, 0]) {   // nut-pocket side up, for viewer/otos.html
    if (show == "mount") otos_mount();
    if (show == "board") otos_board();
    if (show == "resistors") resistors();
    if (show == "nuts") nuts();
    if (show == "screws") screws();
    if (show == "plate") plate_piece();
}
else {
    if (show == "all" || show == "mount") color("#f2c230") otos_mount();
    if (show == "all" || show == "board") otos_board();
    if (show == "all" || show == "hardware") hardware();
    if (show == "all") { plate_ghost(); floor_ghost(); }
}
