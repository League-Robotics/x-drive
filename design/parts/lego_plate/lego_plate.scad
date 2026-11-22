// LEGO Technic-style perforated plate, nx x ny holes on the 8 mm LEGO pitch, one unit
// thick. The shop uses 19 x 11 plates (Eric, 2026-11-22); here as a stand-in for the
// mock-up (two of them on the front half of the robot, on the two top end flats).
//
// Frame: corner at the origin, x across nx holes, y along ny, z 0..thick.

nx = 11;
ny = 19;

/* [LEGO standard] */
pitch  = 8;       // V: LEGO stud / Technic hole pitch
hole_d = 4.8;     // V: Technic pin hole
play   = 0.1;     // V: each outer face sits 0.1 in from the pitch grid (n*8 - 0.2)

/* [Our picks] */
thick  = 7.8;     // GUESS: "1 unit high" = a Technic beam's width; Eric's printed plates may differ
$fn = 24;

module lego_plate() difference() {
    translate([play, play, 0]) cube([nx * pitch - 2*play, ny * pitch - 2*play, thick]);
    for (i = [0 : nx - 1], j = [0 : ny - 1])
        translate([pitch/2 + i * pitch, pitch/2 + j * pitch, -1]) cylinder(d = hole_d, h = thick + 2);
}

lego_plate();
echo(str("lego plate ", nx, " x ", ny, ": ", nx * pitch, " x ", ny * pitch, " x ", thick));
