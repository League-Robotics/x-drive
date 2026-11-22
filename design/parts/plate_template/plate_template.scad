// Drill template for the top plate: sits on a corner of the aluminium top plate, its two
// fences hooked over the plate's edges, and shows where to drill the two M4 holes into
// the top bracket's ledge underneath - one each side of the gusset, in the middle of each
// half of the ledge (Eric, 2026-11-21, photos 20261121-1749*-Template.jpg).
// Drill the plate through the template, then use the plate to drill the bracket.
//
// v1 (2026-11-21).
//
// Assumes (photos 174954, 175007): the plate's corner is flush with the vertical's outer
// corner, and the plate sits on the vertical's top and the bracket ledge.
//
// Two hands: corners related by a half turn have the same pattern, so
//   hand = "A": front-right and back-left corners
//   hand = "B": front-left and back-right corners (the mirror image)
// Frame: u = distance in from the plate edge that the LEDGE POINTS AWAY FROM (the side
// edge, beyond the vertical's web), v = distance in from the other (end) edge.

include <../../lib/tetrix.scad>

hand = "A";   // [A, B]

/* [From shelf_bracket.scad (plug variant, v2), as mounted at the top] */
clr       = 0.3;
ledge_len = 40;
gusset_t  = 6;
ch_half   = tx_outer/2;                    // 16: vertical centre in from each plate edge
ledge_in  = ch_half + clr;                 // ledge starts 16.3 beyond the channel centre
hole_u    = ch_half + ledge_in + ledge_len/2;                  // 52.3 from the side edge
hole_off  = (gusset_t/2 + tx_outer/2) / 2;                     // 9.5 either side of the gusset
holes     = [[hole_u, ch_half - hole_off], [hole_u, ch_half + hole_off]];   // [u, v]: v = 6.5, 25.5

/* [Our picks] */
guide_d = 4.6;      // PICK: guide for a 4.5 mm (M4 clearance) drill; prints a bit small
top_t   = 4;        // PICK
fence_t = 3;        // PICK
fence_h = 6;        // PICK: below the plate's top face
size_u  = 66;       // PICK
size_v  = 36;       // PICK
$fn = 48;

assert(hole_off - guide_d/2 > gusset_t/2 + 1, "hole hits the gusset");
assert(hole_off + guide_d/2 < tx_outer/2 - 1, "hole runs off the ledge");

sv = hand == "A" ? 1 : -1;   // hand B is the mirror image across the end edge

module body() {
    // top plate lies on the aluminium; fences drop down outside its two edges
    translate([-fence_t, -fence_t, 0]) cube([size_u + fence_t, size_v + fence_t, top_t]);
    translate([-fence_t, -fence_t, -fence_h]) cube([fence_t, size_v + fence_t, fence_h + 0.01]);
    translate([-fence_t, -fence_t, -fence_h]) cube([size_u + fence_t, fence_t, fence_h + 0.01]);
}

module template() difference() {
    scale([1, sv, 1]) difference() {
        body();
        for (h = holes) translate([h[0], h[1], -1]) cylinder(d = guide_d, h = top_t + 2);
    }
    // labels and arrow engraved in the top, never mirrored
    translate([28, sv * (size_v - 7), top_t - 0.8]) linear_extrude(1)
        text(hand == "A" ? "FR / BL" : "FL / BR", size = 5, halign = "center", valign = "center", font = "Liberation Sans:style=Bold");
    // arrow: the way the ledge points, away from the side edge
    translate([8, sv * size_v/2, top_t - 0.8]) linear_extrude(1)
        polygon([[0, -1.2], [10, -1.2], [10, -3], [15, 0], [10, 3], [10, 1.2], [0, 1.2]]);
}

part = "print";   // [print, check]
if (part == "print")
    translate([0, 0, top_t]) rotate([180, 0, 0]) template();   // top face on the bed, fences up, no supports
else
    template();

echo(str("hand ", hand, ": holes at u = ", hole_u, ", v = ", holes[0][1], " and ", holes[1][1], " from the plate edges"));
