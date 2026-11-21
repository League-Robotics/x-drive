// Shelf bracket: clamps anywhere along a vertical TETRIX MAX channel and gives
// a flat ledge for a shelf to sit on. From Eric's clay mock-up
// (photos/20261121-0848*-Bracket.jpg, -084915, -084921).
//
// v1 (2026-11-21): SLIDES IN FROM THE SIDE. Eric: with a full sleeve "you have to
// slide over the top ... If I want to take a bracket out to put one in, I can't
// unless I take the rest of the frame apart." So the bracket now goes onto the
// channel through its open side and can be put on or taken off with the frame built.
// Two variants, to print and try both (Eric, 2026-11-21):
//   variant = "open_back": collar with its back wall (behind the web) cut off.
//                          Side cheeks cover the flanges; nuts sit in the cheeks.
//   variant = "plug":      no collar. Just the plug in the U plus the ledge; bolts
//                          clamp flange - plug - flange, nuts on the aluminium.
//   variant = "sleeve":    v0, full collar, slides down from the top. Kept for reference.
// Eric: "You're squeezing the plastic ... and you're bolting to the metal, so I
// think [plug only] will work fine."
//
// Datum: the vertical channel's frame (lib/tetrix.scad): channel along Z, outside
// footprint centred on X=0,Y=0, closed web at +Y, flanges at +-X, open side at -Y.
// z = 0 is the bottom of the bracket. The ledge comes off the OPEN side (-Y); it has
// to, because the plug enters the U from that side and carries the ledge.
// Insertion: the bracket moves +Y onto the channel.
//
// The flange centreline has a hole every 8 mm (Ø3.7 and Ø8 alternating), so the
// bracket can be bolted at any 16 mm step up the beam.
//
// Use: 8 brackets, about 2 shelves, 4 verticals (Eric, 2026-11-21). The shelf
// itself is not decided yet (own metal, or bought), so the ledge is generic.

include <../../lib/tetrix.scad>

part    = "assembly";   // [assembly, print, sweep_check]
variant = "plug";       // [open_back, plug, sleeve]
show_channel = true;
channel_len  = 160;     // display only
at_z = 64;              // display only: bracket bottom height on the channel (multiple of 16)

// Ledge left plain by default: shelves will vary, so holes get drilled to suit
// (Eric, 2026-11-21). Also used at the TOP of each vertical, under the crossbar
// (photo 085928-Bracket-top): bottom at z = 288 - 48 = 240, a 16 mm step.
shelf_holes = false;

/* [Our picks] */
clr       = 0.3;        // PICK: gap per side, printed part to aluminium
sleeve_h  = 48;         // PICK: bracket height (3 hole pitches)
collar_t  = 4;          // PICK: collar / cheek wall
ledge_len = 40;         // PICK: how far the ledge sticks out past the channel
ledge_t   = 5;          // PICK: ledge thickness
gusset_t  = 6;          // PICK: gusset rib thickness
shelf_hole_d = 4.3;     // PICK: M4 clearance, prints a bit small
shelf_hole_pitch = 24;  // PICK: on the goBILDA 8 mm grid
bolt_d    = 3.5;        // PICK: M3 through-bolts

// v2 (2026-11-21, Eric): plug variant, screws THREAD INTO THE PLASTIC instead of
// through-bolts (not enough long screws). One 6-32 socket-head screw from each side,
// through the flange's Ø3.7 hole, into a tapered hole: Ø3.3 (the 6-32 major
// diameter, Eric: 0.13 in) at the plug face, narrowing to Ø1.5 at the middle, so
// it gets tighter the further it goes in.
tapped      = true;     // plug variant only
tap_d_face  = 3.3;      // M (Eric): 6-32 major diameter at the plug face
tap_d_mid   = 1.5;      // M (Eric): at the middle of the block
nut_af    = 5.5 + 0.4;  // PICK: M3 nut across flats + allowance
nut_h     = 2.6;
eps       = 0.01;
$fn       = 64;

x_bolts = [8, 24, 40];  // z, through both flanges on the centreline

outer  = tx_outer + 2*clr + 2*collar_t;          // collar outside width
ch_o   = tx_outer/2 + clr;                       // channel outside half-width + gap
width  = variant == "plug" ? tx_outer : outer;   // ledge width across X
// The face the ledge grows from (-Y side). Plug-only: just clear of the flange edges.
y_face = variant == "plug" ? -ch_o : -outer/2;

module hex_pocket(len) { rotate([0, 0, 30]) cylinder(d = nut_af / cos(30), h = len, $fn = 6); }

module body() {
    if (variant == "sleeve")
        translate([-outer/2, -outer/2, 0]) cube([outer, outer, sleeve_h]);
    else if (variant == "open_back")
        // collar without its back wall: stops flush with the web's outside face
        translate([-outer/2, -outer/2, 0]) cube([outer, outer/2 + tx_outer/2, sleeve_h]);
    // plug (all variants): fills the U, and joins to the ledge root
    translate([0, 0, 0]) linear_extrude(sleeve_h) tx_plug_2d(clr);
    // ledge root: stops exactly at the open edge (y = -16) so it clears the flange
    // edges going in; a joiner inside the plug's width overlaps the plug to fuse them
    translate([-width/2, y_face, 0]) cube([width, -y_face - tx_outer/2, sleeve_h]);
    pi_ = tx_outer/2 - tx_wall - clr;
    translate([-pi_, -tx_outer/2 - 0.5, 0]) cube([2*pi_, 1, sleeve_h]);
}

module bracket() {
    difference() {
        union() {
            body();
            // ledge
            translate([-width/2, y_face - ledge_len, sleeve_h - ledge_t])
                cube([width, ledge_len + eps, ledge_t]);
            // gusset under the ledge
            hull() {
                translate([-gusset_t/2, y_face - eps, 0]) cube([gusset_t, eps, sleeve_h - ledge_t + eps]);
                translate([-gusset_t/2, y_face - ledge_len, sleeve_h - ledge_t]) cube([gusset_t, ledge_len, eps]);
            }
        }
        if (variant != "plug") translate([0, 0, -1]) linear_extrude(sleeve_h + 2) tx_u_slot_2d(clr);
        for (z = x_bolts) translate([0, 0, z]) {
            if (variant == "plug" && tapped) {
                pf = tx_outer/2 - tx_wall - clr;   // plug face, 13.7 from the centre
                for (sx = [-1, 1]) rotate([0, sx * 90, 0]) {
                    cylinder(d1 = tap_d_mid, d2 = tap_d_face, h = pf);
                    translate([0, 0, pf - eps]) cylinder(d = tap_d_face, h = 5);  // clear past the ledge root
                }
            } else
            rotate([0, 90, 0]) cylinder(d = bolt_d, h = outer + 2, center = true);
            if (variant != "plug")
                translate([-outer/2 - eps, 0, 0]) rotate([0, 90, 0]) rotate([0, 0, 90]) hex_pocket(nut_h + eps);
        }
        if (shelf_holes) for (sx = [-1, 1]) translate([sx * shelf_hole_pitch/2, y_face - ledge_len/2, sleeve_h - ledge_t - 1])
            cylinder(d = shelf_hole_d, h = ledge_t + 2);
    }
}

// The aluminium walls swept along the insertion path (bracket moves +Y, so relative
// to the bracket each wall comes in from +Y). Must not hit the bracket.
module channel_sweep() {
    far = 200;
    for (sx = [-1, 1])   // flanges, grown by clr
        translate([sx > 0 ? tx_outer/2 - tx_wall - clr : -tx_outer/2 - clr, -tx_outer/2, -1])
            cube([tx_wall + 2*clr, far, sleeve_h + 2]);
    translate([-ch_o, tx_outer/2 - tx_wall - clr, -1]) cube([2*ch_o, far, sleeve_h + 2]);  // web
}

for (z = x_bolts) assert((z - 8) % 8 == 0, "bolt misses the flange hole row");
// bolts at bottom + 8, 24, 40 with the bottom on a 16 step land on the Ø3.7 holes
// (tx_face_holes: small at 8 + 16k), so a 6-32 head bears on the flange
assert(at_z % 16 == 0, "bracket must sit on a 16 mm step so the bolts hit holes");
assert(shelf_hole_pitch/2 - shelf_hole_d/2 > gusset_t/2 + 2, "shelf screw head hits the gusset");

module bolt_rods() color("dimgray")
    for (z = x_bolts) translate([0, 0, z]) rotate([0, 90, 0])
        cylinder(d = 3, h = (variant == "plug" ? tx_outer : outer) + 8, center = true);

piece = "all";          // [all, body, channel, bolts] one piece alone, for the 3D viewer

if (part == "assembly") {
    translate([0, 0, at_z]) {
        if (piece == "all" || piece == "body") color("limegreen") bracket();
        if (piece == "all" || piece == "bolts") bolt_rods();
    }
    if ((piece == "all" && show_channel) || piece == "channel") color("silver", 0.9) tetrix_channel(channel_len);
} else if (part == "print") {
    // upside down: ledge flat on the bed, body and gusset grow up
    translate([0, 0, sleeve_h]) rotate([180, 0, 0]) bracket();
} else if (part == "sweep_check") {
    // export this: an EMPTY result means the bracket slides on from the side
    intersection() { bracket(); channel_sweep(); }
}

echo(str("variant ", variant, ": ledge ", width, " wide x ", ledge_len, " out, body ", sleeve_h, " tall"));
