// Lidar pavilion for the Slamtec RPLIDAR C1 (Eric, 2026-11-22).
//
//  * Base plate, 11 x 11 LEGO units (88 x 88). The lidar sits on top, held by 4 x M2.5
//    screws up from underneath (heads sunk into the bottom face). The plate bolts down to
//    the robot through LEGO-pitch holes around the lidar, from the top; which ones get used
//    is decided later.
//  * Pavilion: a 9 x 9 LEGO-unit top plate (72 x 72) over the lidar for the Wi-Fi antennas,
//    on four fins. The fins lie on the diagonals in planes through the lidar's spin axis, so
//    the beam meets each one edge-on. They are 0.8 thick in a band around the scan plane and
//    3 thick above and below it (much stiffer in twist than 0.8 all the way). Each fin ends
//    in a flared foot; 2 x 6-32 per foot come up through the base plate (heads sunk) into
//    tapered holes in the foot.
//  * Two printed parts. Base prints as it sits. Pavilion prints upside down, top plate on
//    the bed; the feet flare out at 45 degrees, so no supports.
//
// Frame: origin at the centre of the base plate's bottom face; x, y along the plate sides;
// z up. The lidar's cable leaves toward -y.

/* [What to make] */
piece = "assembly";   // base | pavilion | lidar | scan | screws | lego | assembly | print_base | print_pavilion

/* [RPLIDAR C1, datasheet v1.1 fig. 4-1 (mm, +-0.2)] */
lid_w      = 55.6;   // V: base square
lid_base_h = 23.1;   // V
lid_h      = 41.3;   // V: overall
lid_scan_h = 29.8;   // V: laser emit/receive height above the bottom face
lid_holes  = 43;     // V: 4 x M2.5 on a 43 square, centred
lid_thread = 4;      // V: screws must go in no more than 4
lid_head_d = 49.5;   // GUESS: scaled off the side view (not dimensioned)
lid_corner = 3;      // GUESS: base corner radius

/* [LEGO] */
pitch  = 8;          // V
play   = 0.1;        // V: faces 0.1 inside the grid
hole_d = 4.9;        // PICK: 4.8 Technic hole, a little open for printing (as lego_adapter)

/* [Base plate] */
base_n = 11;         // PICK: 88 square, the width of one 11 x 19 LEGO plate
base_t = 6;          // PICK
m25_d     = 2.9;     // PICK: M2.5 clearance
m25_head  = 5.0;     // V 4.5 cap head + clearance
m25_cb    = 2.8;     // V 2.5 head + 0.3; leaves 3.2 of plate, so an M2.5 x 6 goes 2.8 into the lidar

/* [Pavilion] */
top_n   = 9;         // Eric: 9 x 9 LEGO units
top_t   = 5;         // PICK
top_gap = 5;         // PICK: clear air over the lidar head
fin_t   = 3;         // PICK: fin thickness away from the scan plane
fin_thin = 0.8;      // PICK: in the scan band (Eric: 0.5 to 1); two 0.4 perimeters
band    = 6;         // PICK: half-height of the thin band around the scan plane
fin_in_lo  = 42;     // PICK: fin inner edge, distance from the axis, beside the lidar base (corner at 39.3)
fin_out_lo = 59;     // PICK: fin outer edge at the base plate
fin_in_hi  = 37;     // PICK: inner edge under the top plate
fin_out_hi = 48;     // PICK: outer edge under the top plate
pad   = [28.6, 43.6];// PICK: foot pad, x and y range in its quadrant (clear of the lidar's 27.8)
pad_h = 3;           // PICK
flare_h = 12;        // PICK: pad to fin over 12 high, no steeper than 45 degrees
foot_screws = [[49, 4.5], [49, -4.5]];  // PICK: (along the diagonal, across it)

/* [6-32 into the feet, from under the base (as switch_frame)] */
s632_d    = 3.8;     // V: clearance
s632_head = 6.5;     // V 5.5 cap head + clearance
s632_cb   = 3.8;     // V 3.5 head + 0.3; leaves 2.2 of plate: 6-32 x 3/8 goes 7.3 into the foot
tap_d_face = 3.3;    // as switch_frame
tap_d_end  = 2.0;
tap_depth  = 9;

$fn = 40;

use <../lego_plate/lego_plate.scad>   // context for the viewer: the 11 x 19 LEGO plate it sits on

// ---- derived ----
base_w  = base_n * pitch - 2*play;          // 87.8
top_w   = top_n * pitch - 2*play;           // 71.8
z_lid   = base_t;                           // lidar bottom
z_scan  = z_lid + lid_scan_h;               // 35.8
z_top0  = z_lid + lid_h + top_gap;          // underside of the top plate
z_top1  = z_top0 + top_t;
z_base_top_lid = z_lid + lid_base_h;        // top of the lidar's square base
ch = (fin_t - fin_thin) / 2;                // 45-degree step into the thin band

function grid(n) = [for (i = [0 : n - 1]) (i - (n - 1)/2) * pitch];
function rot(p, a) = [p[0]*cos(a) - p[1]*sin(a), p[0]*sin(a) + p[1]*cos(a)];
// fin-local (along the diagonal u, across it v) -> xy, for the fin at angle a
function uv(p, a) = rot(p, a);
corners = [45, 135, 225, 315];
foot_pts = [for (a = corners, s = foot_screws) uv(s, a)];
lid_pts  = [for (sx = [-1, 1], sy = [-1, 1]) [sx, sy] * lid_holes/2];

function in_pad(p) = min(abs(p[0]), abs(p[1])) >= pad[0] - hole_d/2 - 0.5;
// base: every LEGO hole clear of the lidar footprint and the four foot pads
base_holes = [for (x = grid(base_n), y = grid(base_n)) let(p = [x, y])
              if (max(abs(x), abs(y)) - hole_d/2 - 0.3 > lid_w/2 + 0.5 && !in_pad(p)) p];
// top: every LEGO hole clear of where a fin meets the plate
function on_fin(p) = let(r = norm(p), a = atan2(p[1], p[0]), d = min([for (c = corners) abs(r * sin(a - c))]))
                     d < fin_t/2 + hole_d/2 + 0.4 && r > fin_in_hi - hole_d/2 && r < fin_out_hi + hole_d;
top_holes = [for (x = grid(top_n), y = grid(top_n)) let(p = [x, y]) if (!on_fin(p)) p];

// fin outer and inner edges, distance from the axis at height z
function lerp(a, b, t) = a + (b - a) * t;
function fin_out(z) = lerp(fin_out_lo, fin_out_hi, (z - z_lid) / (z_top0 - z_lid));
function fin_in(z)  = z < z_base_top_lid + 2 ? fin_in_lo
                      : lerp(fin_in_lo, fin_in_hi, (z - z_base_top_lid - 2) / (z_top0 - z_base_top_lid - 2));

// ---- checks ----
m25_len = 6;   // V: M2.5 x 6 cap screw
assert(m25_len - (base_t - m25_cb) <= lid_thread && m25_len - (base_t - m25_cb) >= 2, "M2.5 must go 2..4 into the lidar");
assert(fin_in(z_scan) > lid_w/2 * sqrt(2) + 1, "fin too close to the lidar in the scan band");
assert(fin_in_lo > lid_w/2 * sqrt(2) + 2, "fin rubs the lidar base corner");
assert(fin_in_hi > lid_head_d/2 + 5, "fin rubs the lidar head");
assert(pad[0] > lid_w/2 + 0.5, "foot pad on the lidar");
assert(pad[1] < base_w/2, "foot pad off the base plate");
assert(fin_out_hi < top_w/2 * sqrt(2) - 1, "fin sticks out past the top plate corner");
assert(fin_out_lo * cos(45) < base_w/2 - 1, "fin foot off the base plate");
assert(z_scan - band - ch > z_lid + pad_h + flare_h, "foot flare reaches the scan band");
// flare half-width at the tapped hole's tip, at 45 degrees from the fin
for (s = foot_screws) assert(abs(s[1]) + tap_d_face/2 + 0.8 < fin_t/2 + (pad_h + flare_h - tap_depth), "tapped hole breaks out of the flare");

// ---- parts ----
module rsquare(w, r) offset(r) square(w - 2*r, center = true);

module base_plate() difference() {
    linear_extrude(base_t) rsquare(base_w, 2);
    for (p = base_holes) translate([p[0], p[1], -1]) cylinder(d = hole_d, h = base_t + 2);
    for (p = lid_pts) translate([p[0], p[1], 0]) {
        translate([0, 0, -1]) cylinder(d = m25_d, h = base_t + 2);
        translate([0, 0, -1]) cylinder(d = m25_head, h = m25_cb + 1);
    }
    for (p = foot_pts) translate([p[0], p[1], 0]) {
        translate([0, 0, -1]) cylinder(d = s632_d, h = base_t + 2);
        translate([0, 0, -1]) cylinder(d = s632_head, h = s632_cb + 1);
    }
}

// one fin, along +u (the x axis here), before turning onto its diagonal
module fin_profile() {   // (u, z) outline, extruded across v
    rotate([90, 0, 0]) linear_extrude(height = fin_t + 2, center = true) polygon([
        [fin_in_lo, z_lid], [fin_out_lo, z_lid], [fin_out(z_top0 + 1), z_top0 + 1],
        [fin_in_hi, z_top0 + 1], [fin_in_lo, z_base_top_lid + 2]]);
}
module fin_waist() {     // (v, z) thickness: fin_t, necking to fin_thin across the scan band
    z0 = z_scan - band; z1 = z_scan + band; h = fin_t/2; t = fin_thin/2;
    rotate([90, 0, 90]) linear_extrude(height = 200, center = true) polygon([
        [-h, z_lid - 1], [h, z_lid - 1], [h, z0 - ch], [t, z0], [t, z1], [h, z1 + ch], [h, z_top1],
        [-h, z_top1], [-h, z1 + ch], [-t, z1], [-t, z0], [-h, z0 - ch]]);
}
// foot: pad on the base plate (drawn in the 45-degree quadrant, turned onto the fin), hulled up into the fin
module foot_flare(a) hull() {
    rotate(a - 45) translate([pad[0], pad[0], z_lid]) cube([pad[1] - pad[0], pad[1] - pad[0], pad_h]);
    zf = z_lid + pad_h + flare_h;
    rotate(a) translate([fin_in(zf) + 0.2, -fin_t/2 + 0.1, zf - 0.01]) cube([fin_out(zf) - fin_in(zf) - 0.4, fin_t - 0.2, 0.01]);   // just inside the fin: no touching edges
}

module pavilion() difference() {
    union() {
        translate([0, 0, z_top0]) linear_extrude(top_t) rsquare(top_w, 2);
        for (a = corners) {
            rotate(a) intersection() { fin_profile(); fin_waist(); }
            foot_flare(a);
        }
    }
    for (p = top_holes) translate([p[0], p[1], z_top0 - 1]) cylinder(d = hole_d, h = top_t + 2);
    for (p = foot_pts) translate([p[0], p[1], z_lid - 0.01]) cylinder(d1 = tap_d_face, d2 = tap_d_end, h = tap_depth);
}

// stand-ins for the viewer
module lidar() translate([0, 0, z_lid]) difference() {
    union() {
        linear_extrude(lid_base_h) rsquare(lid_w, lid_corner);
        cylinder(d = lid_head_d, h = lid_h, $fn = 96);
        translate([-3, -lid_w/2 - 12, 1]) cube([6, 13, 3]);   // cable, toward -y
    }
    for (p = lid_pts) translate([p[0], p[1], -1]) cylinder(d = 2.5, h = lid_thread + 1);
}
module scan_plane() translate([0, 0, z_scan - 0.25]) difference() {
    cylinder(r = 60, h = 0.5, $fn = 180);   // just past the fins
    translate([0, 0, -1]) cylinder(r = lid_head_d/2 + 0.5, h = 3, $fn = 96);
}
module screws() {
    for (p = lid_pts) translate([p[0], p[1], 0]) {      // M2.5 x 6 cap
        translate([0, 0, base_t - m25_cb - 2.5]) cylinder(d = 4.5, h = 2.5);
        translate([0, 0, base_t - m25_cb]) cylinder(d = 2.5, h = 6);
    }
    for (p = foot_pts) translate([p[0], p[1], 0]) {     // 6-32 x 3/8 cap
        translate([0, 0, base_t - s632_cb - 3.5]) cylinder(d = 5.5, h = 3.5);
        translate([0, 0, base_t - s632_cb]) cylinder(d = 3.5, h = 9.5);
    }
}

if (piece == "base") base_plate();
else if (piece == "pavilion") pavilion();
else if (piece == "lidar") lidar();
else if (piece == "scan") scan_plane();
else if (piece == "screws") screws();
else if (piece == "lego") translate([-44, -44, -7.8]) lego_plate();   // lidar at one end of an 11 x 19 plate
else if (piece == "print_base") base_plate();
else if (piece == "print_pavilion") translate([0, 0, z_top1]) rotate([180, 0, 0]) pavilion();   // top plate on the bed
else { base_plate(); pavilion(); color("dimgray") lidar(); }

echo(str("lidar mount: base ", base_w, " sq x ", base_t, ", ", len(base_holes), " LEGO holes; top ", top_w,
         " sq x ", top_t, " at z ", z_top0, "..", z_top1, ", ", len(top_holes), " LEGO holes; scan plane z ", z_scan,
         ", fin ", fin_thin, " thick there, ", fin_in(z_scan), "..", fin_out(z_scan), " from the axis"));
