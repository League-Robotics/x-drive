// Next-gen base, MOCK-UP v3 (2026-12-01; v2: real omni wheels, 103 drive wheels, axles on one line;
// v3: packs slide out the back, real pack and XL pulley CAD, C baffles, wider channel)
// v4: the motors are goBILDA's own CAD
// v5: the baffles are bought AndyMark am-3974 cross plates (a Z, 74.5 high); the deck comes down to 101 with
//     slots over the drive wheels; the packs hang from the deck through a cut-out in the bottom panel (Eric)
// v6: the outer rails are bought AndyMark am-3920 end plates (a C, 84.6 high), so the top plate is flat: no folds
// v7 (Eric): the outer rails are flipped, long flange on top over the wheels, so they need no notches. The frame
//     rides 7 higher, the outer belt loops use 24-tooth pulleys, and a 1/8 in bar spaces each baffle off the top plate
// v8 (Eric): the base plate goes all the way across the bottom, with holes for the wheels. Rails and baffles both
//     stand on it, so the spacer bar on each baffle grows to 10 (3/8 in bar); all pulleys are 24-tooth: the "shell and inner baffles" frame of
// sketch 8 (../sketches/8_baffle.png), six wheels, two motors, two belt loops a side.
//
// Robot frame: origin on the FLOOR under the centre of the base;
// x to the RIGHT (across), y FORWARD, z UP. Millimetres.
//
//   openscad -D 'show="shell"' -o shell.stl base.scad     (one piece, in place)
//   show = "all" for everything.
//
// Sheet parts are drawn folded with square corners: no bend radius, no bend
// allowance, no corner relief. This is a mock-up to look at, not a cutting file.

show = "all";

/* [Measured] */
wheel_d   = 103;     // Eric (2026-12-01): the drive wheels are 103. Part not identified: a plain cylinder here
/* [Vendor: goBILDA 5202-0002-0019 spec sheet] */
motor_len = 116.5;   // body
motor_d   = 37.5;
shaft_d   = 6;
shaft_len = 24;
motor_pcd = 16;      // 4 x M4 on a 16 square
/* [Vendor: goBILDA 3624-0014-0096 omni wheel, from its STEP] */
omni_d    = 96;
omni_w    = 24;      // 24.4 over the rollers
omni_stl  = "../../vendor/gobilda/stl/3624-0014-0096.lo.stl";   // light copy, tools/decimate_stl.py; axis along y
/* [Eric's numbers] */
base      = 457.2;   // 18 in square: FTC R101
holder_h  = 18;      // Eric: the battery holder adds about 18 to the pack's height
/* [Vendor CAD Eric supplied] */
pack      = [75, 116, 65.6];    // Makita LXT 18 V 5 Ah: width, slide length, height (from the STEP)
pack_stl  = "../../vendor/makita/stl/makita-lxt-18v-5a-battery.stl";   // x = slide, latch end at x = 111 (charge lights at x = -5); rails up, top at z = 20.6
pulley_stl = "../../vendor/pulley/stl/Imperial-XL-30T.stl";            // axis z: flange -3, teeth 0..14.5, flange to 17.5, collar to 32.5
pulley_w  = 20.5;    // the pulley without its collar (Eric): z = -3 to 17.5
pulley_od = 55.6;    // over the flanges
belt_r    = 24.25;   // 30 teeth x 0.2 in pitch
belt_w    = 9.5;     // 3/8 in XL belt
/* [Vendor: AndyMark am-3974 AM14U Family Cross Plate, from its STEP and layout print] */
baf_stl   = "../../vendor/andymark/stl/am-3974_AM14U_Family_Cross_Plate.stl";
// CAD frame: x along, 0..558.8 (22 in); y across the web, 0..74.55; web at z = -22.23..-19.05;
// short flange at y = 0 out to z = 0; long flange at y = 74.55 out to z = -63.5; 1.125 in hole at x = 279.4.
baf_h     = 74.55;   // 2.935 in
tb        = 3.18;    // 0.125 in
baf_long  = 41.27;   // long flange beyond the web: bottom, toward the middle, takes the bottom panel
baf_short = 19.05;   // short flange beyond the web: top, toward the wheel, riveted to the deck
baf_cut   = 101.6;   // cut all 4 in off one end, so the big hole is 50.8 ahead of the motor, not under it
/* [Vendor: AndyMark am-3920 AM14U Family End Plate, from its STEP and layout print] */
rail_stl  = "../../vendor/andymark/stl/am-3920_AM14U_Family_End_Plate.stl";
// CAD frame: x along, 0..787.4 (31 in); web at y = 0..3.17; flanges out to +y; z across the web, -81.41..3.17;
// short flange (34.9) at the z = 3.17 edge, long flange (54.0) at the z = -81.41 edge.
rail_h    = 84.58;   // 3.33 in over the flanges
tr        = 3.18;    // 0.125 in
rail_short = 34.93;  // BOTTOM flange now, from the outside face: stops short of the wheels
rail_long  = 53.97;  // TOP flange now, from the outside face: over the wheels
/* [Listings, unchecked] */
rack      = [280, 200, 274];    // 10-inch 4U rack: width, depth, height
/* [Guessed] */
t         = 2.3;     // top plate and bottom panel: 11 gauge, from memory
wheel_w   = 30;      // drive wheel width
blk       = [8, 40, 28];        // bearing block: thickness, along, height
axle_d    = 8;
/* [Our picks] */
deck_under = wheel_d + 2 + tr;   // underside of the top plate: the rail's top flange is 2 over the drive wheels
teeth      = 24;     // all pulleys: small enough to clear the rail's bottom flange and the base plate
gear_r     = 16;     // the motor's gearbox, its first 41.8, is only 32 across (from its CAD)
gap_out    = 5;      // outer block to outer pulley: keeps the drive wheel clear of the rail's top flange
chan       = 2*(blk[0] + pulley_w) + gap_out + 2 + wheel_w;   // wheel channel: block, pulley, wheel, pulley, block
end_in     = 60;     // end axles in from the front and back
baf_len    = base;      // baffles, rails and bottom panel are all the full 18 in
rivet_d    = 4.2;

baf_under = deck_under - rail_h;    // the baffles stand on the base plate, level with the rails' undersides
spacer    = rail_h - baf_h;         // bar between each baffle and the top plate: the rail is this much taller (10.03; 3/8 in bar is 9.53)
eps = 0.01;
$fn = 64;

h   = base/2;
xb  = h - tr - chan;                // wheel-side face of the baffle (|x|)
xw  = h - tr - blk[0] - gap_out - pulley_w - wheel_w/2;   // wheel centre (|x|)
rail_bot = deck_under - rail_h;     // underside of the outer rails
az  = wheel_d/2;                    // axle height: ALL axles on one line (Eric, 2026-12-01)
drop = (wheel_d - omni_d)/2;        // so the omnis ride this far above the floor
ays = [h - end_in, 0, -(h - end_in)];   // axle y: front, centre, rear
function axz(i) = az;
top = deck_under + t;

echo(gearbox_over_flange = az - gear_r - baf_under - tb, pack_above_floor = deck_under - holder_h - pack[2], omni_above_floor = drop, deck_top = top, rail_above_floor = rail_bot, baffle_h = deck_under - baf_under,
     chan = chan, spacer = spacer, clearance = baf_under - t,
     motor_gap = 2*(xb - tb - motor_len));
assert(az + wheel_d/2 + 1.5 < deck_under - tr, "drive wheels must clear the rail's top flange");
assert(az - (pulley_od/2 - 4)*teeth/30 - 4 > rail_bot + tr + 1, "pulley flanges must clear the rail's bottom flange");
assert(baf_long < 41.8, "baffle flange must stay under the gearbox, not the wider motor");
assert(az - gear_r > baf_under + tb + 1, "gearbox must clear the baffle's bottom flange");
assert(deck_under - holder_h - pack[2] > 12, "packs too near the floor");
assert(az - pulley_od/2 > 20, "pulley flange too near the floor");
assert(xb - tb - motor_len > 0, "motors must not meet in the middle");
assert(h - rail_short > xw + wheel_w/2 + 1, "drive wheel must clear the rail's bottom flange");

module mirx() { children(); mirror([1, 0, 0]) children(); }

// ---- sheet parts -------------------------------------------------------------
pack_x    = pack[0]/2 + 5;          // pack centres, either side of the centre line
rear_open = [2*(pack_x + pack[0]/2 + 5), deck_under - holder_h];   // opening in the rear side: width, top
module shell() {    // the top plate: flat, no folds, no slots
  difference() {
    translate([-h, -h, deck_under]) cube([base, base, t]);
    mirx() for (y = [-200:50:200]) translate([xb + baf_short/2, y, deck_under - 1]) cylinder(d = rivet_d, h = t + 2);
    mirx() for (y = [-200:50:200]) translate([h - rail_long + 10, y, deck_under - 1]) cylinder(d = rivet_d, h = t + 2);
  }
}

module rail() {     // right-hand outer rail; mirror for the left. The bought C, cut to 18 in and drilled: no notches.
  difference() {
    // long flange up: CAD x -> robot -y, CAD y -> robot -x, CAD z -> robot -z
    multmatrix([[0, -1, 0, h], [-1, 0, 0, base/2], [0, 0, -1, deck_under - 81.41], [0, 0, 0, 1]])
      intersection() {
        import(rail_stl, convexity = 10);
        translate([0, -1, -85]) cube([base, 60, 90]);
      }
    for (i = [0:2]) translate([h - tr - 1, ays[i], az]) rotate([0, 90, 0]) cylinder(d = axle_d + 1, h = tr + 2);
  }
}

module spacers() {  // 3/8 x 1 in flat bar on top of each baffle
  mirx() translate([xb - tb, -base/2, deck_under - spacer]) cube([25.4, base, spacer]);
}

module baffle() {   // right-hand one; mirror for the left. The bought Z, cut to length, with our holes.
  difference() {
    // CAD x -> robot -y, CAD y -> robot -z, CAD z -> robot x
    multmatrix([[0, 0, 1, xb + 19.05], [-1, 0, 0, baf_cut + baf_len/2], [0, -1, 0, deck_under - spacer], [0, 0, 0, 1]])
      intersection() {
        import(baf_stl, convexity = 10);
        translate([baf_cut, -1, -70]) cube([baf_len, 80, 75]);
      }
    for (i = [0:2]) translate([xb - tb - 1, ays[i], axz(i)]) rotate([0, 90, 0]) cylinder(d = (i == 1 ? 14 : axle_d + 1), h = tb + 2);
    for (a = [-1, 1], b = [-1, 1]) translate([xb - tb - 1, a*motor_pcd/2, az + b*motor_pcd/2]) rotate([0, 90, 0]) cylinder(d = 4.3, h = tb + 2);
  }
}

function chord(d, z) = 2*sqrt(pow(d/2, 2) - pow(az - z, 2));   // width of a wheel at height z
pack_cut = [2*(pack_x + pack[0]/2 + 5), pack[1] + 12];   // cut-out in the base plate under the packs
module bottom() {   // the base plate: all the way across (Eric), with a hole for each wheel
  zt = baf_under;   // its top face
  difference() {
    translate([-h, -h, zt - t]) cube([base, base, t]);
    mirx() for (i = [0:2]) {
      d = i == 1 ? wheel_d : omni_d;  w = i == 1 ? wheel_w : omni_w;
      n = chord(d, zt) + 14;
      translate([xw - w/2 - 4, ays[i] - n/2, zt - t - 1]) cube([w + 8, n, t + 2]);
    }
    mirx() for (y = [-200:80:200]) {
      translate([xb - tb - baf_long/2, y, zt - t - 1]) cylinder(d = 4.3, h = t + 2);
      translate([h - rail_short/2 - 2, y, zt - t - 1]) cylinder(d = 4.3, h = t + 2);
    }
    translate([-pack_cut[0]/2, -h - 1, zt - t - 1]) cube([pack_cut[0], pack_cut[1] + 1, t + 2]);
  }
}

// ---- bought parts (stand-ins) --------------------------------------------------
module wheel_at(i) { translate([xw, ays[i], axz(i)]) rotate([0, 90, 0]) children(); }
module traction() { mirx() wheel_at(1) cylinder(d = wheel_d, h = wheel_w, center = true); }
module omni() {
  mirx() for (i = [0, 2]) translate([xw, ays[i], axz(i)]) rotate([0, 0, 90]) import(omni_stl, convexity = 6);
}
module axles() {
  mirx() for (i = [0:2]) translate([xb - (i == 1 ? 0 : tb), ays[i], axz(i)]) rotate([0, 90, 0]) cylinder(d = axle_d, h = h - xb + (i == 1 ? 0 : tb));
}
module blocks() {
  mirx() for (i = [0:2]) {
    translate([h - tr - blk[0], ays[i] - blk[1]/2, axz(i) - blk[2]/2]) cube(blk);
    translate([xb, ays[i] - blk[1]/2, axz(i) - blk[2]/2]) cube(blk);
  }
}
motor_stl = "../../vendor/gobilda/stl/5202-0002-0019.stl";   // goBILDA's STEP: axis z, mounting face at z = 0, shaft to +24, body to -116.7
module motors() {
  mirx() translate([xb - tb, 0, az]) rotate([0, 90, 0]) import(motor_stl, convexity = 6);
}
// Pulleys bolt to the wheel faces (Eric). Centre wheel: one on each face. n = 0: outer face, loop to the
// front wheel; n = 1: inner face, loop to the rear wheel. The omnis are narrower, so their pulleys stand
// off the omni's face on a spacer that is not modelled.
module pulley_at(n, i) {
  s = n == 0 ? 1 : -1;
  translate([xw + s*wheel_w/2, ays[i], az]) rotate([0, s*90, 0]) children();
}
module one_pulley(k) {   // k = 1: the 30-tooth STL. k < 1: the same shape shrunk across, a stand-in for a smaller pulley
  translate([0, 0, 3]) scale([k, k, 1]) intersection() { import(pulley_stl, convexity = 6); translate([0, 0, -3]) cylinder(d = 60, h = pulley_w); }
}
module belts() {
  mirx() for (n = [0, 1]) {
    e = n == 0 ? 0 : 2;
    k = teeth/30;
    for (i = [1, e]) pulley_at(n, i) one_pulley(k);
    difference() {
      hull() for (i = [1, e]) pulley_at(n, i) translate([0, 0, 3 + 7.25 - belt_w/2]) cylinder(r = belt_r*k + 1, h = belt_w);
      hull() for (i = [1, e]) pulley_at(n, i) translate([0, 0, 3 + 7.25 - belt_w/2 - 1]) cylinder(r = belt_r*k - 0.4, h = belt_w + 2);
    }
  }
}
// Packs hang from holders bolted under the deck, rails up, latch end at the back, and slide out backward.
pack_y0 = -h + 1 + 111;    // CAD origin: the latch end (x = 111 in the CAD) is 1 inside the rear face
module packs() {
  for (s = [-1, 1]) translate([s*pack_x, pack_y0, deck_under - holder_h - 20.6]) rotate([0, 0, -90]) import(pack_stl, convexity = 6);
}
module holders() {         // stand-in for the bought holder: only its 18 thick deck
  for (s = [-1, 1]) translate([s*pack_x - 42, pack_y0 - 108, deck_under - holder_h]) cube([84, 96, holder_h]);
}
module rack(shelf) {
  p = 15;
  for (a = [-1, 1], b = [-1, 1]) translate([a*(rack[0]/2 - p/2) - p/2, b*(rack[1]/2 - p/2) - p/2, 0]) cube([p, p, rack[2]]);
  for (z = shelf ? [0, rack[2] - 3] : [rack[2] - 3]) translate([-rack[0]/2, -rack[1]/2, z]) cube([rack[0], rack[1], 3]);
  if (!shelf) for (b = [-1, 1]) translate([-rack[0]/2, b*(rack[1]/2 - p/2) - p/2, 0]) cube([rack[0], p, 3]);
}
module racks() {
  translate([0, rack[1]/2, top]) rack(true);
  translate([0, -rack[1]/2, top]) rack(true);
}

if (show == "all" || show == "shell")     color("#9aa5b1") shell();
if (show == "all" || show == "rail_r")    color("#4f7cac") rail();
if (show == "all" || show == "rail_l")    color("#4f7cac") mirror([1, 0, 0]) rail();
if (show == "all" || show == "spacers")   color("#c0c6cc") spacers();
if (show == "all" || show == "baffle_r")  color("#6b3fa0") baffle();
if (show == "all" || show == "baffle_l")  color("#6b3fa0") mirror([1, 0, 0]) baffle();
if (show == "all" || show == "bottom")    color("#b26a00") bottom();
if (show == "all" || show == "traction")  color("#3a424a") traction();
if (show == "all" || show == "omni")      color("#e0a84a") omni();
if (show == "all" || show == "axles")     color("#c0c6cc") axles();
if (show == "all" || show == "blocks")    color("#b3261e") blocks();
if (show == "all" || show == "motors")    color("#f2c230") motors();
if (show == "all" || show == "belts")     color("#1f2933") belts();
if (show == "all" || show == "packs")     color("#3a424a") packs();
if (show == "all" || show == "holders")   color("#1e8a8a") holders();
if (show == "all" || show == "racks")     color("#1c64b0") racks();

if (show == "inside") {   // for a check picture: everything under the shell
  color("#6b3fa0") { baffle(); mirror([1, 0, 0]) baffle(); }
  color("#4f7cac") { rail(); mirror([1, 0, 0]) rail(); }
  color("#c0c6cc") spacers();
  color("#b26a00") bottom();
  color("#3a424a") { traction(); packs(); }
  color("#e0a84a") omni();
  color("#c0c6cc") axles();
  color("#b3261e") blocks();
  color("#f2c230") motors();
  color("#1f2933") belts();
  color("#1e8a8a") holders();
}
