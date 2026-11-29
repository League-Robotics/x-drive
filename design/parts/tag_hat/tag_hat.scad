// Tag hat for the lidar pavilion (Eric, 2026-11-29).
//
// A thin flat plate the size of the pavilion's deck, to carry an AprilTag. Plain pegs on its
// underside drop into the deck's LEGO pin holes: they locate the hat but do not snap, so it lifts
// straight off. The pegs are plain cylinders (no collar, no well).
//
// The deck has no holes beside its leg slots, and those gaps are not symmetric (one corner hole
// and one neighbour per corner). The hat leaves out the mirror-image holes too, so its peg
// pattern is square and symmetric and it goes on in any of the four turns. The
// tag goes on the flat top face.
//
// Printed UPSIDE DOWN: the tag face on the bed, pegs pointing up. No supports.
//
// Frame: as the deck in lidar_legs.scad. Origin on the spin axis; the hat sits on the deck's top
// face (z_top1), pegs going down into it.
//
// hat = hat | print | assembly
include <../lidar_mount/lidar_legs.scad>
part = "none";
hat = "assembly";

/* [Eric's numbers] */
hat_t   = 1.5;       // Eric: about 1.5 thick
peg_d   = 4.6;       // Eric: fits the pin holes (bore 4.95) without snapping
peg_len = 3.5;       // Eric: about half a stud's worth

/* [Our picks] */
peg_at   = 3;        // Eric: four pegs only. PICK: 3 holes out from the centre each way, (+-24, +-24)
hat_r    = 2;        // corner radius, as the deck

hat_w = top_w;       // 71.6, the deck

// holes the hat stays out of: the deck's missing ones and their mirror images
function sym(p) = [for (sx = [-1, 1], sy = [-1, 1], sw = [0, 1]) sw ? [sx * p[1], sy * p[0]] : [sx * p[0], sy * p[1]]];
function is_in(p, list) = len([for (q = list) if (norm(p - q) < 0.01) 1]) > 0;
function ok(p) = len([for (q = sym(p)) if (!is_in(q, deck_holes)) 1]) == 0;
pegs = [for (sx = [-1, 1], sy = [-1, 1]) [sx, sy] * peg_at * pitch];
for (p = pegs) assert(ok(p), "peg at a hole the deck (or its mirror image) lacks");

echo(str("tag hat: ", hat_w, " sq x ", hat_t, ", ", len(pegs), " pegs ", peg_d, " x ", peg_len,
         ", ", 2 * pd_pin_r - peg_d, " loose in the ", 2 * pd_pin_r, " bore, ", peg_len - pd_cb_depth - pd_taper, " of peg in the straight bore (below the deck hole's counterbore and cone)"));
for (p = pegs) assert(is_in(p, deck_holes), "peg with no deck hole");
for (p = pegs) for (q = sym(p)) assert(is_in(q, pegs), "peg pattern not symmetric");
assert(peg_d < 2 * pd_pin_r - 0.2, "peg would grip the hole");
assert(peg_len > pd_cb_depth + pd_taper + 1.5, "peg barely reaches the bore");

module peg() rotate_extrude($fn = 48) polygon([
    [0, 0.01], [peg_d/2, 0.01], [peg_d/2, -peg_len], [0, -peg_len]]);   // square end (Eric): the deck hole's own cone leads it in

// as mounted: plate from z_top1 up, pegs down into the deck
module tag_hat() translate([0, 0, z_top1]) {
    linear_extrude(hat_t) rsquare(hat_w, hat_r);
    for (p = pegs) translate([p[0], p[1], 0]) peg();
}

if (hat == "hat") tag_hat();
else if (hat == "print") translate([0, 0, z_top1 + hat_t]) rotate([180, 0, 0]) tag_hat();   // tag face on the bed
else if (hat == "check") intersection() { tag_hat(); deck(); }   // must be empty
else if (hat == "assembly") {
    color("#3fae4a") base_plate();
    color("dimgray") lidar();
    for (a = corners) rotate(a - 45) { color("#b04ad0") foot(); color("#3a7be3") rotate(45) leg(); }
    color("#e3a33a") deck();
    color("#f2f2f2") translate([0, 0, 12]) tag_hat();   // lifted to show the pegs
}
