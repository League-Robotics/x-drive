// TETRIX MAX channel (Pitsco), from the vendor STEP files (vendor/tetrix/).
// Numbers read from the STEP with FreeCAD on 2026-11-21 (not measured by Eric).
//
// Frame: channel stands on Z=0, runs up +Z. Outside footprint centred on X=0,Y=0.
// Closed web at +Y (y = 14..16), flanges at x = +-(14..16), open side at -Y.

/* [From vendor STEP] */
tx_outer   = 32;     // outside width and depth
tx_wall    = 2.0;    // sheet thickness
tx_hole_sm = 3.7;    // #6-32 clearance holes
tx_hole_lg = 8.0;    // centre holes
tx_pitch   = 16;     // hole pitch along the channel; first Ø8 at 16 from the end

// Standard lengths (mm) and their STL files.
function tx_stl(len) = str("../vendor/tetrix/stl/",
    len == 32  ? "39065_TXM-32mmChannel"  :
    len == 96  ? "39066_TXM-96mmChannel"  :
    len == 160 ? "39067_TXM-160mmChannel" :
    len == 288 ? "39068_TXM-288mmChannel" : "39069_TXM-416mmChannel", ".stl");

// The real channel, from the vendor CAD, in the frame above.
// `path_prefix` lets callers in other folders fix the relative path.
module tetrix_channel(len = 288, path_prefix = "") {
    translate([0, 0, len]) import(str(path_prefix, tx_stl(len)));
}

// Hole centres on one face, as [z, across] pairs, for the first `upto` mm
// from the end. `across` is measured along the face from its centreline.
function tx_face_holes(upto = 32) = [
    for (z = [8 : 16 : upto]) [z, 0, tx_hole_sm],              // small, centreline, between big holes
    for (z = [16 : 16 : upto]) [z, 0, tx_hole_lg],             // big, centreline
    for (z = [16 : 32 : upto]) each [[z, -8, tx_hole_sm], [z, 8, tx_hole_sm]],  // 16 mm PCD, across
];

// ---- Shapes for printed parts that grip a channel (2D, in the channel's XY frame) ----

// The channel's U cross-section grown by `clr`: cut this to make a slot the
// channel slides into. Runs a little past the open side (-Y) so the cut is clean.
module tx_u_slot_2d(clr) {
    o = tx_outer/2 + clr;
    i = tx_outer/2 - tx_wall - clr;
    difference() {
        translate([-o, -o - 1]) square([2*o, 2*o + 1]);
        translate([-i, -o - 2]) square([2*i, (o + 2) + i]);
    }
}

// The inside of the U shrunk by `clr`: a plug that fills the channel so bolts
// through both flanges clamp solid. Flush with the open edge at y = -tx_outer/2.
module tx_plug_2d(clr) {
    i = tx_outer/2 - tx_wall - clr;
    translate([-i, -tx_outer/2]) square([2*i, tx_outer/2 + i]);
}
