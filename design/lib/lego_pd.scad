// Part Designer LEGO fits for printed holes: copied verbatim from the League's
// cad-cam-models repo (github.com/League-Robotics/cad-cam-models, locally
// /Volumes/Proj/proj/CAD/gears), scad/lego.scad, "Holes for parts we 3D print"
// and pd_blind_pin_hole, 2026-11-28. Garage rule: never type LEGO dimensions in
// yourself (wiki: cad-design-projects/guidelines, LEGO parts). Re-copy, don't edit.
//
//     include <../../lib/lego_pd.scad>

// ---- Holes for parts we 3D print ----------------------------------------
// From Part Designer, the League's fork (lego3d.jointheleague.org,
// github.com/league-infrastructure/partdesigner, src/measurements.ts and
// config.ts, default settings). Its holes are tuned for printing; Technic.scad
// above is exact LEGO and is not. In Part Designer every outside face sits
// pd_edge in from the 8 mm cell, so one cell is pd_unit - 2 * pd_edge thick.
pd_unit = 8;
pd_edge = 0.2;            // edgeMargin
pd_cb_r = 3.2;            // interiorRadius: counterbore
pd_cb_depth = 0.89;       // pinHoleOffset: counterbore depth from the face
pd_pin_r = 2.475;         // pinHoleRadius: bore
pd_taper = 1.0;           // basePinTaper: cone from counterbore to bore on the bed face (35.94 deg)
pd_axle_half = 0.5 * 2.02; // axleHoleSize: half the width of the cross's arms
pd_fn = 32;               // subdivisionsPerQuarter 8, vertex at 0 deg
pd_cell = pd_unit - 2 * pd_edge;

// Printed pin hole to subtract, through a wall of thickness h with its bed
// (bottom) face at z = 0. taper: the cone on the bed face so the step prints
// without support (off: a flat step, as upstream Part Designer). ext carries
// the counterbore out past both faces for a clean cut.
module pd_pin_hole(h = pd_cell, taper = true, ext = 1) {
    t = taper ? pd_taper : 0;
    rotate_extrude($fn = pd_fn) polygon([
        [0, -ext], [pd_cb_r, -ext], [pd_cb_r, pd_cb_depth], [pd_pin_r, pd_cb_depth + t],
        [pd_pin_r, h - pd_cb_depth], [pd_cb_r, h - pd_cb_depth], [pd_cb_r, h + ext], [0, h + ext]]);
}

// Printed axle hole to subtract: the cross clipped by the bore circle, straight
// through (no counterbore or taper), bed face at z = 0.
module pd_axle_hole(h = pd_cell, ext = 1) {
    translate([0, 0, -ext]) linear_extrude(h + 2 * ext) intersection() {
        circle(r = pd_pin_r, $fn = pd_fn);
        union() {
            square([2 * pd_axle_half, 2 * pd_pin_r + 1], center = true);
            square([2 * pd_pin_r + 1, 2 * pd_axle_half], center = true);
        }
    }
}

// Printed pin hole going in from a face, blind: counterbore and taper at the
// face (z = 0), bore to `depth` along +z, no counterbore at the far end (so it
// can stop short of a crossing hole). 8 deep takes half a 2L pin.
module pd_blind_pin_hole(depth = pd_unit, taper = true, ext = 1) {
    t = taper ? pd_taper : 0;
    rotate_extrude($fn = pd_fn) polygon([
        [0, -ext], [pd_cb_r, -ext], [pd_cb_r, pd_cb_depth], [pd_pin_r, pd_cb_depth + t], [pd_pin_r, depth], [0, depth]]);
}
