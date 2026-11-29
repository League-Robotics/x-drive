// Lidar pavilion v5: printed in pieces (idea 2, 2026-11-28).
// Four flat legs, each printed lying on its flat face so the print lines run the length of the
// leg; each leg's bottom tab glues into a printed foot, and the foot is held to the existing v4
// base plate by four LEGO 2L friction pins (same holes as v4). The top tab glues into a slot in
// the deck (deck not printed yet).
//
// The leg's 0.8 neck around the scan plane is cut from the top face only (as printed), so the bed
// face is one flat plane; the leg is shifted 1.1 sideways so the neck is centred on the diagonal
// through the spin axis (edge-on to the beam). The thick parts stand off to one side.
//
// part = assembly | leg | foot | deck | print_leg | print_foot | print_deck | print_set
include <lidar_mount.scad>
piece = "none";
part = "assembly";

tab    = 4;            // PICK: glue tab length into a slot
tab_in = 2;            // PICK: tab inset from the leg's inner and outer edges (leaves shoulders)
slot_c = 0.2;          // PICK: glue gap each side of a tab
foot_h = 14;           // PICK: 8 pin hole + 1.8 roof + 4.2 slot
z_leg0 = z_lid + foot_h;          // leg starts on the foot's top face
vo     = -fin_thin / 2;           // the leg's flat face, in its own frame (v across the leg)
d_neck = fin_t - fin_thin;        // 45-degree step into the neck, top face only

// leg outline in its own frame, glue tabs included (one outline, so the leg is one clean body):
// u (radial) along x, z up
z0_ = z_leg0; ti = tab_in;
module leg_side() polygon([
    [fin_in(z0_) + ti, z0_ - tab], [fin_out(z0_) - ti, z0_ - tab], [fin_out(z0_) - ti, z0_], [fin_out(z0_), z0_],
    [fin_out_hi, z_top0], [fin_out_hi - ti, z_top0], [fin_out_hi - ti, z_top0 + tab], [fin_in_hi + ti, z_top0 + tab],
    [fin_in_hi + ti, z_top0], [fin_in_hi, z_top0], [fin_in_lo, z_base_top_lid + 2], [fin_in(z0_), z0_], [fin_in(z0_) + ti, z0_]]);
// thickness, as (v, z): flat at v = vo, stepped on the other face
module leg_thick() polygon([
    [vo, z_lid - 10], [vo + fin_t, z_lid - 10], [vo + fin_t, z_scan - band - d_neck], [vo + fin_thin, z_scan - band],
    [vo + fin_thin, z_scan + band], [vo + fin_t, z_scan + band + d_neck], [vo + fin_t, z_top1 + 10], [vo, z_top1 + 10]]);

module leg() intersection() {
    rotate([90, 0, 0]) linear_extrude(height = 20, center = true) leg_side();
    rotate([90, 0, 90]) linear_extrude(height = 200, center = true) leg_thick();
}
// slot for a tab (in the leg's frame), with the glue gap
module tab_slot(u0, u1, z0) translate([u0 + tab_in - slot_c, vo - slot_c, z0]) cube([u1 - u0 - 2 * tab_in + 2 * slot_c, fin_t + 2 * slot_c, tab + slot_c]);

// foot for the leg on the +x+y diagonal (others are rotated copies)
module foot() difference() {
    translate([pad[0], pad[0], z_lid]) cube([pad[1] - pad[0], pad[1] - pad[0], foot_h]);
    rotate(45) tab_slot(fin_in(z_leg0), fin_out(z_leg0), z_leg0 - tab - slot_c);
    for (q = pin_at) translate([q[0], q[1], z_lid]) pd_blind_pin_hole(pin_depth, taper = false);
}

// deck: 9 x 9 LEGO units, one cell thick, Part Designer pin holes (cone on the top face), with a
// glue slot under each leg's top tab; holes that would come within 0.8 of a slot are left out
su0 = fin_in_hi + tab_in - slot_c; su1 = fin_out_hi - tab_in + slot_c;   // slot extent along the leg
sv0 = vo - slot_c; sv1 = vo + fin_t + slot_c;                            // and across it
function near_slot(p) = len([for (a = corners) let(u = p[0] * cos(a) + p[1] * sin(a), v = -p[0] * sin(a) + p[1] * cos(a))
    if (u > su0 - pd_cb_r - 0.8 && u < su1 + pd_cb_r + 0.8 && v > sv0 - pd_cb_r - 0.8 && v < sv1 + pd_cb_r + 0.8) 1]) > 0;
deck_holes = [for (x = grid(top_n), y = grid(top_n)) let(p = [x, y]) if (!near_slot(p)) p];
module deck() difference() {
    translate([0, 0, z_top0]) linear_extrude(top_t) rsquare(top_w, 2);
    for (p = deck_holes) pin_hole_down(p, z_top1, top_t);
    for (a = corners) rotate(a) tab_slot(fin_in_hi, fin_out_hi, z_top0 - slot_c);
}

// ---- checks ----
echo(str("v5 deck: ", len(deck_holes), " pin holes"));
assert(z_lid + pin_depth + 1 < z_leg0 - tab - slot_c, "pin holes break into the tab slot");
assert(z_scan - band - d_neck > z_leg0 + 2, "neck step reaches the foot");

// ---- print orientations ----
module print_leg() translate([-fin_in_lo, z_top0 + tab, -vo]) rotate([90, 0, 0]) leg();   // flat face on the bed
module print_foot() translate([-pad[0], pad[1], z_leg0]) rotate([180, 0, 0]) foot();   // slot face on the bed, pin holes open up

if (part == "leg") rotate(45) leg();
else if (part == "foot") foot();
else if (part == "print_leg") print_leg();
else if (part == "print_foot") print_foot();
else if (part == "print_set") {   // four legs and four feet on one plate
    for (i = [0:3]) translate([i * 20, 0, 0]) print_leg();
    for (i = [0:3]) translate([i * 20, 50, 0]) print_foot();
}
else if (part == "deck") deck();
else if (part == "print_deck") translate([0, 0, z_top1]) rotate([180, 0, 0]) deck();   // top face on the bed: cones there, slots open upward
else if (part == "assembly") {
    color("#3fae4a") base_plate();
    color("dimgray") lidar();
    for (a = corners) rotate(a - 45) { color("#b04ad0") foot(); color("#3a7be3") rotate(45) leg(); }
    color("#e3a33a") deck();
}
