// Lidar pavilion for the Slamtec RPLIDAR C1 (Eric, 2026-11-22; v2 to v4 2026-11-28).
//
//  * Base plate, 11 x 11 LEGO units, one cell (7.6) thick, a Part Designer pin hole in every
//    cell (cone on the top face) except beside the lidar screws. The lidar sits on top, held by
//    4 x M2.5 up from underneath (heads sunk into the bottom face). The plate bolts or pins down
//    to the robot through the LEGO holes; which ones is decided later.
//  * Pavilion: a 9 x 9 LEGO-unit top plate (72 x 72) over the lidar for the Wi-Fi antennas,
//    on four fins. The fins lie on the diagonals in planes through the lidar's spin axis, so
//    the beam meets each one edge-on. They are 0.8 thick in a band around the scan plane and
//    3 thick above and below it (much stiffer in twist than 0.8 all the way). Each fin ends
//    in a foot that covers four of the base's pin holes; each gets a LEGO 2L friction pin (Eric,
//    v4: four per foot, not glued, not screwed): half in the base, half in a blind pin hole up
//    into the foot. The foot is a solid block one pin deep, then flares up into the fin.
//  * Two printed parts, both UPSIDE DOWN (Eric, v2): top faces on the bed, so the pin-hole
//    cones print on the bed and the M2.5 head pockets open upward. The pavilion's feet flare
//    out at 45 degrees. No supports anywhere.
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

/* [LEGO: Part Designer fits, from lib/lego_pd.scad (never typed in here)] */
include <../../lib/lego_pd.scad>
pitch = pd_unit;

/* [Base plate] */
base_n = 11;         // PICK: 88 square, the width of one 11 x 19 LEGO plate
base_t = pd_cell;    // one LEGO cell, 7.6, so pins seat properly
m25_d     = 2.9;     // PICK: M2.5 clearance
m25_head  = 5.0;     // V 4.5 cap head + clearance
m25_cb    = 2.8;     // V 2.5 head + 0.3; leaves 4.8 of plate
m25_len   = 8;       // V: M2.5 x 8 cap screw, so 3.2 into the lidar

/* [Pavilion] */
top_n   = 9;         // Eric: 9 x 9 LEGO units
top_t   = pd_cell;   // one LEGO cell
top_gap = 5;         // PICK: clear air over the lidar head
fin_t   = 3;         // PICK: fin thickness away from the scan plane
fin_thin = 0.8;      // PICK: in the scan band (Eric: 0.5 to 1); two 0.4 perimeters
band    = 6;         // PICK: half-height of the thin band around the scan plane
fin_in_lo  = 42;     // PICK: fin inner edge, distance from the axis, beside the lidar base (corner at 39.3)
fin_out_lo = 59;     // PICK: fin outer edge at the base plate
fin_in_hi  = 37;     // PICK: inner edge under the top plate
fin_out_hi = 48;     // PICK: outer edge under the top plate
pad   = [28.4, 43.6];// PICK: foot block, x and y range in its quadrant (lidar 27.8, base edge 43.8)
flare_h = 12;        // PICK: pad to fin over 12 high, no steeper than 45 degrees
pin_at  = [[32, 32], [32, 40], [40, 32], [40, 40]];  // the four base pin holes under each foot (first quadrant)
pin_depth = pd_unit; // half a 2L pin (Part Designer blind hole default)
pad_h = pin_depth + 1;   // PICK: solid block over the pin holes, 1 of roof

$fn = 40;

use <../lego_plate/lego_plate.scad>
include <../../lib/Technic.scad/Technic.scad>   // real-part model of the 2L pin, viewer only (MIT, from cad-cam-models)   // context for the viewer: the 11 x 19 LEGO plate it sits on

// ---- derived ----
base_w  = base_n * pitch - 2*pd_edge;       // 87.6
top_w   = top_n * pitch - 2*pd_edge;        // 71.6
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
pin_pts  = [for (sx = [-1, 1], sy = [-1, 1], q = pin_at) [sx * q[0], sy * q[1]]];
lid_pts  = [for (sx = [-1, 1], sy = [-1, 1]) [sx, sy] * lid_holes/2];

// base: a hole in every cell (garage rule: full grid), except where one would run into a
// lidar screw's head pocket
function near_lid_screw(p) = min([for (q = lid_pts) norm(p - q)]) < pd_cb_r + m25_head/2 + 0.8;
base_holes = [for (x = grid(base_n), y = grid(base_n)) let(p = [x, y]) if (!near_lid_screw(p)) p];
// top: every LEGO hole clear of where a fin meets the plate
function on_fin(p) = let(r = norm(p), a = atan2(p[1], p[0]), d = min([for (c = corners) abs(r * sin(a - c))]))
                     d < fin_t/2 + pd_cb_r + 0.4 && r > fin_in_hi - pd_cb_r && r < fin_out_hi + pd_cb_r;
top_holes = [for (x = grid(top_n), y = grid(top_n)) let(p = [x, y]) if (!on_fin(p)) p];

// fin outer and inner edges, distance from the axis at height z
function lerp(a, b, t) = a + (b - a) * t;
function fin_out(z) = lerp(fin_out_lo, fin_out_hi, (z - z_lid) / (z_top0 - z_lid));
function fin_in(z)  = z < z_base_top_lid + 2 ? fin_in_lo
                      : lerp(fin_in_lo, fin_in_hi, (z - z_base_top_lid - 2) / (z_top0 - z_base_top_lid - 2));

// ---- checks ----
assert(m25_len - (base_t - m25_cb) <= lid_thread && m25_len - (base_t - m25_cb) >= 2, "M2.5 must go 2..4 into the lidar");
assert(fin_in(z_scan) > lid_w/2 * sqrt(2) + 1, "fin too close to the lidar in the scan band");
assert(fin_in_lo > lid_w/2 * sqrt(2) + 2, "fin rubs the lidar base corner");
assert(fin_in_hi > lid_head_d/2 + 5, "fin rubs the lidar head");
assert(pad[0] > lid_w/2 + 0.5, "foot pad on the lidar");
assert(pad[1] < base_w/2, "foot pad off the base plate");
assert(fin_out_hi < top_w/2 * sqrt(2) - 1, "fin sticks out past the top plate corner");
assert(fin_out_lo * cos(45) < base_w/2 - 1, "fin foot off the base plate");
assert(z_scan - band - ch > z_lid + pad_h + flare_h, "foot flare reaches the scan band");
for (p = pin_pts) assert(min(abs(p[0]), abs(p[1])) - pd_cb_r > pad[0] && max(abs(p[0]), abs(p[1])) + pd_cb_r < pad[1], "pin hole off its foot pad");
for (p = pin_pts) assert(len([for (q = base_holes) if (norm(p - q) < 0.01) 1]) == 1, "foot pin has no base hole");

// ---- parts ----
module rsquare(w, r) offset(r) square(w - 2*r, center = true);

// Part Designer pin hole through a plate whose top face is at z_face; the cone goes on the
// top face, which is the bed face (the plates print upside down)
module pin_hole_down(p, z_face, h) translate([p[0], p[1], z_face]) mirror([0, 0, 1]) pd_pin_hole(h);

module base_plate() difference() {
    linear_extrude(base_t) rsquare(base_w, 2);
    for (p = base_holes) pin_hole_down(p, base_t, base_t);
    for (p = lid_pts) translate([p[0], p[1], 0]) {
        translate([0, 0, -1]) cylinder(d = m25_d, h = base_t + 2);
        translate([0, 0, -1]) cylinder(d = m25_head, h = m25_cb + 1);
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
    for (p = top_holes) pin_hole_down(p, z_top1, top_t);
    foot_pin_holes();
}

// blind pin holes up into the feet from their bottom faces (printed: open upward, no overhang;
// no cone, which only matters on the bed face)
module foot_pin_holes() for (p = pin_pts) translate([p[0], p[1], z_lid]) pd_blind_pin_hole(pin_depth, taper = false);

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
module screws() for (p = lid_pts) translate([p[0], p[1], 0]) {   // M2.5 cap, head in its pocket
    translate([0, 0, m25_cb - 2.5]) cylinder(d = 4.5, h = 2.5);
    translate([0, 0, m25_cb]) cylinder(d = 2.5, h = m25_len);
}

if (piece == "base") base_plate();
else if (piece == "pavilion") pavilion();
else if (piece == "lidar") lidar();
else if (piece == "scan") scan_plane();
else if (piece == "screws") screws();
else if (piece == "pins") for (p = pin_pts) translate([p[0], p[1], z_lid - technic_height_in_mm]) technic_pin(1, true, 1, true, $fn = 32);   // 2L friction pin, collar at the joint
else if (piece == "foot_holes") intersection() { foot_pin_holes(); translate([-50, -50, z_lid]) cube([100, 100, 20]); }   // for the break-out check
else if (piece == "lego") translate([-44, -44, -7.8]) lego_plate();   // lidar at one end of an 11 x 19 plate
else if (piece == "print_base") translate([0, 0, base_t]) rotate([180, 0, 0]) base_plate();   // top face on the bed
else if (piece == "print_pavilion") translate([0, 0, z_top1]) rotate([180, 0, 0]) pavilion();   // top plate on the bed
else if (piece == "none") ;   // for files that include this one for its modules
else { base_plate(); pavilion(); color("dimgray") lidar(); }

echo(str("lidar mount: base ", base_w, " sq x ", base_t, ", ", len(base_holes), " LEGO holes; top ", top_w,
         " sq x ", top_t, " at z ", z_top0, "..", z_top1, ", ", len(top_holes), " LEGO holes; scan plane z ", z_scan,
         ", M2.5 x ", m25_len, " goes ", m25_len - (base_t - m25_cb), " into the lidar, fin ", fin_thin, " thick there, ", fin_in(z_scan), "..", fin_out(z_scan), " from the axis"));
