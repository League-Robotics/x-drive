// Next-gen base, MOCK-UP v1 (2026-12-01): the "shell and inner baffles" frame of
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
wheel_d   = 102;     // Eric, roughly: fixed wheels and omnis measured 101 to 103
/* [Vendor: goBILDA 5202-0002-0019 spec sheet] */
motor_len = 116.5;   // body
motor_d   = 37.5;
shaft_d   = 6;
shaft_len = 24;
motor_pcd = 16;      // 4 x M4 on a 16 square
/* [Eric's numbers] */
base      = 457.2;   // 18 in square: FTC R101
fold      = 76.2;    // 3 in shell sides, from a 24 in square
/* [Listings, unchecked] */
pack      = [75, 113, 62];      // Makita BL1850B: width, slide length, height
rack      = [280, 200, 274];    // 10-inch 4U rack: width, depth, height
/* [Guessed] */
t         = 2.3;     // shell and bottom panel: 11 gauge, from memory
tb        = 3.3;     // baffle: 8 gauge, from memory
wheel_w   = 30;
drop      = 3;       // centre wheels lower than the end wheels
blk       = [8, 40, 28];        // bearing block: thickness, along, height
axle_d    = 8;
pulley    = [26, 8];            // diameter, width
pack_mount = 15;
/* [Our picks] */
deck_under = 107;    // underside of the shell top: 2 over the end wheels
baf_under  = 28;     // underside of the baffles
chan       = 72;     // wheel channel, shell side to baffle
flange_top = 25;     // baffle top flange, toward the middle, riveted to the shell
flange_bot = 20;     // baffle bottom flange, toward the wheel, takes the bottom panel
end_in     = 60;     // end axles in from the front and back
baf_len    = base - 2*t - 1;
rivet_d    = 4.2;

eps = 0.01;
$fn = 64;

h   = base/2;
xb  = h - t - chan;                 // wheel-side face of the baffle (|x|)
xw  = h - t - blk[0] - 3 - wheel_w/2;   // wheel centre (|x|)
az  = wheel_d/2;                    // centre axle height
ays = [h - end_in, 0, -(h - end_in)];   // axle y: front, centre, rear
function axz(i) = az + (i == 1 ? 0 : drop);
top = deck_under + t;

echo(deck_top = top, shell_edge = top - fold, baffle_h = deck_under - baf_under,
     bottom_panel = [2*(xb + flange_bot), baf_len], clearance = baf_under - t,
     motor_gap = 2*(xb - tb - motor_len));
assert(axz(0) + wheel_d/2 < deck_under, "end wheels must fit under the deck");
assert(az - motor_d/2 > baf_under, "motor must clear the bottom panel");
assert(xb - tb - motor_len > 0, "motors must not meet in the middle");
assert(top - fold < az - blk[2]/2, "outer bearing block must sit on the shell side");

module mirx() { children(); mirror([1, 0, 0]) children(); }

// ---- sheet parts -------------------------------------------------------------
pack_hole = [190, 170];             // hole in the deck over the packs: across, along
pack_y    = -(20 + pack[1]/2 + 22); // pack centre
module shell() {
  difference() {
    union() {
      translate([-h, -h, deck_under]) cube([base, base, t]);
      mirx() translate([h - t, -h, top - fold]) cube([t, base, fold]);
      for (s = [-1, 1]) translate([-h, s > 0 ? h - t : -h, top - fold]) cube([base, t, fold]);
    }
    translate([-pack_hole[0]/2, pack_y - pack[1]/2 - 12, deck_under - 1]) cube([pack_hole[0], pack_hole[1], t + 2]);
    mirx() for (i = [0:2]) translate([h - t - 1, ays[i], axz(i)]) rotate([0, 90, 0]) cylinder(d = axle_d + 1, h = t + 2);
    mirx() for (y = [-200:50:200]) translate([xb - tb - flange_top/2, y, deck_under - 1]) cylinder(d = rivet_d, h = t + 2);
  }
}

module baffle() {   // right-hand one; mirror for the left
  difference() {
    union() {
      translate([xb - tb, -baf_len/2, baf_under]) cube([tb, baf_len, deck_under - baf_under]);
      translate([xb - tb - flange_top, -baf_len/2, deck_under - tb]) cube([flange_top + eps, baf_len, tb]);
      translate([xb - eps, -baf_len/2, baf_under]) cube([flange_bot + eps, baf_len, tb]);
    }
    for (i = [0:2]) translate([xb - tb - 1, ays[i], axz(i)]) rotate([0, 90, 0]) cylinder(d = (i == 1 ? 14 : axle_d + 1), h = tb + 2);
    for (a = [-1, 1], b = [-1, 1]) translate([xb - tb - 1, a*motor_pcd/2, az + b*motor_pcd/2]) rotate([0, 90, 0]) cylinder(d = 4.3, h = tb + 2);
    for (y = [-200:50:200]) translate([xb - tb - flange_top/2, y, deck_under - tb - 1]) cylinder(d = rivet_d, h = tb + 2);
    for (y = [-200:80:200]) translate([xb + flange_bot/2, y, baf_under - 1]) cylinder(d = 6, h = tb + 2);
  }
}

module bottom() {
  difference() {
    translate([-(xb + flange_bot), -baf_len/2, baf_under - t]) cube([2*(xb + flange_bot), baf_len, t]);
    mirx() for (y = [-200:80:200]) translate([xb + flange_bot/2, y, baf_under - t - 1]) cylinder(d = 4.3, h = t + 2);
  }
}

// ---- bought parts (stand-ins) --------------------------------------------------
module wheel_at(i) { translate([xw, ays[i], axz(i)]) rotate([0, 90, 0]) children(); }
module traction() { mirx() wheel_at(1) cylinder(d = wheel_d, h = wheel_w, center = true); }
module omni() {
  mirx() for (i = [0, 2]) wheel_at(i) {
    cylinder(d = wheel_d - 22, h = wheel_w, center = true);
    for (row = [-1, 1], k = [0:9])
      rotate([0, 0, k*36 + (row > 0 ? 18 : 0)]) translate([wheel_d/2 - 9, 0, row*wheel_w/4])
        rotate([90, 0, 0]) scale([1, 0.7, 1]) resize([18, 18/0.7, 26]) sphere(d = 18, $fn = 24);
  }
}
module axles() {
  mirx() for (i = [0:2]) translate([xb - (i == 1 ? 0 : tb), ays[i], axz(i)]) rotate([0, 90, 0]) cylinder(d = axle_d, h = h - xb + (i == 1 ? 0 : tb));
}
module blocks() {
  mirx() for (i = [0:2]) {
    translate([h - t - blk[0], ays[i] - blk[1]/2, axz(i) - blk[2]/2]) cube(blk);
    translate([xb, ays[i] - blk[1]/2, axz(i) - blk[2]/2]) cube(blk);
  }
}
module motors() {
  mirx() translate([xb - tb, 0, az]) rotate([0, -90, 0]) {
    cylinder(d = motor_d, h = motor_len);
    translate([0, 0, -shaft_len]) cylinder(d = shaft_d, h = shaft_len);
  }
}
px = [xw - wheel_w/2 - 3 - pulley[1]/2, xw - wheel_w/2 - 3 - pulley[1] - 1 - pulley[1]/2];   // front loop, rear loop
module pulley_at(x, i) { translate([x, ays[i], axz(i)]) rotate([0, 90, 0]) children(); }
module belts() {
  mirx() for (n = [0, 1]) {        // n = 0 centre to front, n = 1 centre to rear
    e = n == 0 ? 0 : 2;
    for (i = [1, e]) pulley_at(px[n], i) cylinder(d = pulley[0], h = pulley[1], center = true);
    difference() {
      hull() for (i = [1, e]) pulley_at(px[n], i) cylinder(d = pulley[0] + 3, h = 6, center = true);
      hull() for (i = [1, e]) pulley_at(px[n], i) cylinder(d = pulley[0] + 0.2, h = 7, center = true);
    }
  }
}
module packs() {
  for (s = [-1, 1]) translate([s*(pack[0]/2 + 5), pack_y, 0]) {
    translate([-pack[0]/2, -pack[1]/2, baf_under + pack_mount]) cube(pack);
    translate([-pack[0]/2 - 4, -pack[1]/2, baf_under]) cube([pack[0] + 8, pack[1], pack_mount]);
  }
}
module rack(shelf) {
  p = 15;
  for (a = [-1, 1], b = [-1, 1]) translate([a*(rack[0]/2 - p/2) - p/2, b*(rack[1]/2 - p/2) - p/2, 0]) cube([p, p, rack[2]]);
  for (z = shelf ? [0, rack[2] - 3] : [rack[2] - 3]) translate([-rack[0]/2, -rack[1]/2, z]) cube([rack[0], rack[1], 3]);
  if (!shelf) for (b = [-1, 1]) translate([-rack[0]/2, b*(rack[1]/2 - p/2) - p/2, 0]) cube([rack[0], p, 3]);
}
module racks() {
  translate([0, rack[1]/2, top]) rack(true);
  translate([0, -rack[1]/2, top]) rack(false);
}

if (show == "all" || show == "shell")     color("#9aa5b1") shell();
if (show == "all" || show == "baffle_r")  color("#6b3fa0") baffle();
if (show == "all" || show == "baffle_l")  color("#6b3fa0") mirror([1, 0, 0]) baffle();
if (show == "all" || show == "bottom")    color("#b26a00") bottom();
if (show == "all" || show == "traction")  color("#3a424a") traction();
if (show == "all" || show == "omni")      color("#e0a84a") omni();
if (show == "all" || show == "axles")     color("#c0c6cc") axles();
if (show == "all" || show == "blocks")    color("#b3261e") blocks();
if (show == "all" || show == "motors")    color("#f2c230") motors();
if (show == "all" || show == "belts")     color("#1f2933") belts();
if (show == "all" || show == "packs")     color("#1e7d45") packs();
if (show == "all" || show == "racks")     color("#1c64b0") racks();
