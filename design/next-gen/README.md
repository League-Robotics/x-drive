# Next-generation robot

Ground-up design for the robot that follows the X-drive. The X-drive is the
test bed where ideas get tried; this one is meant to look good and work
better. Everything is open: drivetrain, electrical system, computers.

This directory will hold the notes and research (this file and others beside
it) and the CAD. Status: **notes only, nothing decided** (2026-11-30).

Lines marked (Eric) are what Eric said. Lines marked (ours) are Claude's
commentary and have not been agreed. Numbers marked "from memory" have not
been checked against a datasheet.

## What Eric wants (2026-11-30)

### Size and look
- FTC form factor, about the size of the current robot.
- Neat and tidy. Wiring that will not change (power distribution, for
  example) can be zip-tied down and look finished. Things that do change must
  still be easy to move. Nothing should *have* to be buttoned down; it should
  just be possible when wanted.

### Power
- Much cleaner wire routing and "real robotic power distribution".
- Keep the power tool batteries, but carry two (maybe three).
- Hot swap: pull one battery and replace it while the other keeps the machine
  booted. Both can be swapped, one at a time.
- Rails: 5 V, 12 V, and possibly a higher voltage for the motors.
- The REV Expansion Hub is optional; a different motor controller is fine.
- The motors need not be FTC motors. They could run at a much higher voltage
  (40 V was mentioned); Eric suspects they would work better there.

### Computing and sensors
- A wide and changing mix of computers: several Raspberry Pis, a Jetson Nano,
  and perhaps a small desktop-class machine (a mini PC of the Beelink kind,
  or something like agony or buzzkill).
- Several cameras, and a lidar on top.

### The big idea: a mobile base and a separate tower
- The **base** is a self-contained mobile platform. Its wheel layout can vary
  (differential, two fixed wheels plus two omnis, four omnis, X-drive), or
  there can be several different bases.
- The base carries the batteries, the motors, and its own processor, which
  runs the odometry: one optical flow sensor and one physical dead wheel unit.
- The base offers the tower three things: threaded mounting points, a serial
  port (commands in), and a power output (high-power 12 V).
- With two batteries in the base, pulling one may stop the motors, but the
  12 V output to the tower must not drop.
- The **tower** is whatever goes on top. One idea: a mini rack, with aluminium
  angle uprights drilled and threaded like a 19-inch rack, taking shelves.

## Commentary (ours)

### The base / tower split is the right first decision
It turns one big design into two smaller ones joined by a short written
contract: a bolt pattern, one power connector, one data connector. It also
means the drivetrain choice does not block anything else. The first job is
therefore to write that contract down, before either half is drawn.

The test bed argues for it too. On the X-drive the Pi 4s appear to run from
the REV hub's 5 V outputs, and resetting the hub reboots them
([pis/README.md](../../pis/README.md)). In the new design no computer is
powered through a motor controller.

Suggested additions to the contract:
- An **e-stop / motor-enable line**, so the tower or a button can stop the
  motors without touching computer power.
- A **"power is going away" signal** and battery state on the serial link, so
  tower computers can shut down cleanly.
- Decide whether the data link is USB (simplest for a Pi or PC on top),
  UART, or CAN. Our pick: USB serial, with the protocol kept simple enough
  to carry over a UART later.

### Power: three ways to arrange two packs
A power tool pack is five lithium cells in series, roughly 15 to 21 V (from
memory; depends on the brand, which is not recorded in this repo yet).

| | Motor bus | Pull one pack | Cost |
|---|---|---|---|
| A. Both packs OR-ed onto one bus | Pack voltage, about 18 V | Everything keeps running, motors included | Two ideal-diode controllers. Simplest. |
| B. Packs in series for the motors | About 36 to 40 V | Motors stop, tower stays up (exactly what Eric described) | Each pack needs its own *isolated* converter to the 12 V bus, because the two packs no longer share a ground. |
| C. One pack for motors, one for computers | Pack voltage | Pulling the computer pack kills the computers unless OR-ed anyway | No real advantage over A. |

- A gives hot swap with the least hardware and does not stop the motors.
- B is the only one that gets to 40 V, and its behaviour matches Eric's
  description ("it makes the motors stop, but it doesn't interrupt the 12 V").
- Either way the packs need a low-voltage cut-off on the robot. Many tool
  packs rely on the tool to stop discharging them (from memory; check for the
  brand in use).

### Do the motors want 40 V?
Honest answer: probably not, for this robot. Higher voltage buys top speed
and thinner wires for the same power. The trouble seen on the test bed is
brown-outs and low-speed control, not a lack of speed or power. The goBILDA
Yellow Jackets are 12 V brushed motors; running them far above that shortens
their life. Going to 40 V really means changing to different motors
(brushless, with their own controllers), which is a bigger step than the
voltage alone.

Our pick to start the discussion: arrangement A, motors on the pack bus at
about 18 V through a controller that limits current, and keep 36 to 40 V as
a later base variant. The base/tower contract does not change either way.

### Power to the tower
- Send **12 V** up, at high current, and convert to 5 V on each shelf, right
  next to the computer that uses it. Long 5 V runs at several amps are what
  cause Pi under-voltage warnings.
- A mini PC may want 19 V rather than 12 V, and a Jetson takes a range (both
  from memory). To check before fixing the tower rail at 12 V; the
  alternative is to send raw pack voltage up as a second rail.
- Rough budget (from memory, to be checked): Pi 5 up to 25 W, Pi 4 15 W,
  Jetson 10 to 25 W, mini PC 30 to 65 W. A full tower is 100 to 150 W, so
  the 12 V output needs about 10 to 15 A.
- "Real" distribution: a fused block with one fuse per branch, locking
  connectors of one or two families only (for example XT60 for the main
  feed, XT30 or Powerpole for branches), a main switch, and a separate
  motor-enable.

### Tidy but adjustable
Split the wiring into two kinds:
- **Fixed harness**: inside the base, and a riser up one tower upright
  carrying 12 V and Ethernet. Cut to length, tied down, never touched.
- **Patch leads**: each shelf has a power tap and a network port close by, so
  whatever sits on the shelf connects with a short lead. Moving a computer
  means moving a shelf and two short cables.

### Tower as a mini rack
- The 10-inch "mini rack" standard already exists: panels 254 mm wide, hole
  centres 236.5 mm apart, 1U = 44.45 mm (from memory). The current frame is
  about 312 x 272 outside, so a 10-inch rack fits the footprint. Shelves, Pi
  mounts and small switches can be bought or downloaded for it.
- The other option is our own uprights with M4 holes on an 8 mm pitch, which
  matches goBILDA and the LEGO-spaced parts already made for this robot.
- These can be combined: 10-inch width, with extra holes on the 8 mm pitch.
- Watch the height. A tall tower with a mini PC on a small base tips more
  easily; the batteries low in the base help. The lidar needs to sit above
  the uprights, or they shadow it.

### Drivetrain
Deferred on purpose; the split lets it be. For the record:
- Differential: simplest, best traction and wheel odometry, cannot strafe.
- X-drive: holonomic, but the 45-degree corners waste footprint.
- Mecanum: holonomic in a plain rectangle with FTC parts; roller slip makes
  wheel odometry poor, which the optical flow sensor and dead wheel cover.

## Decisions and answers (dated)

- 2026-11-30 (Eric): batteries are **Makita** (18 V), but the brand is not
  fixed. He wondered whether 12 V packs would save space by dropping a buck
  converter. Ours: they would not. A "12 V max" tool pack is three cells,
  about 9 to 12.6 V over a discharge, so a steady 12 V rail still needs a
  converter, and a harder one (it must step up as well as down). Retail
  listings (they disagree, so approximate): 18 V 5 Ah BL1850B about
  105 to 113 x 73 x 62 mm, 0.61 to 0.64 kg, 90 Wh; 12 V 4 Ah BL1041B about
  87 x 64 x 56 mm, 0.38 kg, 43 Wh. Half the energy for a pack 20 mm shorter.
  Our pick: stay with the 18 V packs.
- 2026-11-30 (Eric): **motors may stop when a pack is pulled**; you do not
  want them moving during a swap anyway. Ours: this does not force the series
  arrangement (B). Arrangement A plus a switch on each battery bay that drops
  the motor-enable line gives the same behaviour with no isolated converters.
  B is only needed if 36 to 40 V motors are wanted.
- 2026-11-30 (Eric): **suspension**. On the garage concrete the test bed
  sometimes sits with two wheels on a high spot and the other two spinning.
  The new base needs some give so wheel loads even out. About 6 mm (1/4 in)
  of travel is enough; something simple, like a pivot and a rubber bumper.
  See "Suspension" below.
- 2026-11-30 (Eric): the tower is a **bought 10-inch rack**. Height still to
  choose; see "Rack height" below.

### Suspension (ours)
Four wheels on a rigid frame only all touch on a flat floor. The simplest cure
is not four springs but one pivot: mount one pair of wheels (front or back) on
a beam that rocks about a pin along the robot's centre line. The base then
stands on three points (two wheels and the pin) and all four wheels always
carry load, with no springs to tune. Rubber bumpers each side limit the rock
to about 6 mm at the wheel.
- It works for every drivetrain on the list; for a differential base the
  rocking pair is the casters or omnis.
- The tower bolts to the fixed half. Until the beam reaches a bumper the
  rocking end gives no resistance to tipping sideways, so the bumpers should
  be close (which the small travel allows) and the heavy parts should sit
  over the fixed pair.
- Motors on the rocking beam need a little slack in their cables. That is
  the one place in the fixed harness that has to flex.

### Rack height (ours)
DeskPi RackMate figures from retail listings (to check on DeskPi's own pages
before buying; listings disagree):

| Rack | Units | Outside W x D x H, mm |
|---|---|---|
| T0 | 4U | 280 x 200 x 274 |
| T1 | 8U | not found; about 200 deep |
| T2 | 12U | 281 x 260 x 596 |

1U is 44.45 mm. The racks are taller than their units alone (4U is 178 mm)
because of the top and bottom plates.

The 280 x 200 footprint fits inside the current frame (about 312 x 272).
With a base about 120 mm tall (a guess: wheel plus battery height) and the
lidar adding about 60 mm:

| Rack | Robot height, about |
|---|---|
| 4U (T0) | 450 mm (18 in, the FTC size limit) |
| 8U (T1) | 630 mm |
| 12U (T2) | 780 mm |

For comparison, the test bed's verticals are 288 mm, close to the T0's 274.
Our pick: **4U**. It keeps the robot at its present size and inside 18 in,
and a tower twice as tall as the base is wide would tip easily. 4U is tight
for everything on the list at once (say 1U of Pis, 1U mini PC, 2U Jetson),
so the network switch and all power conversion should live in the base.

- 2026-11-30 (Eric): **4U rack**, and **no 40 V for now**. So: power
  arrangement A (both packs OR-ed onto one bus at pack voltage), with a
  switch in each battery bay on the motor-enable line.

- 2026-11-30 (Eric): **no REV Expansion Hub.** Other motor controllers, most
  likely of the RoboClaw kind, fed raw battery voltage. One 12 V converter
  for all the electronics; 5 V made where it is needed.
- 2026-11-30 (Eric): first base is an **X-drive, with the rocking-pair
  suspension**.
- 2026-11-30 (Eric): **two processors in the base**: a real-time
  microcontroller (his hunch: a Teensy 4 or similar; an RP2040-class board or
  an Arduino UNO Q were also mentioned) that is a USB device and reads
  encoders, and a Raspberry Pi as the programmable one. So the base has its
  own 5 V converter, and the base's data connection to the tower is
  **Ethernet**.
- 2026-11-30 (ours, NOT yet agreed): Eric said the two batteries go **in
  series**. The sketches keep them side by side on one bus (arrangement A)
  because series conflicts with three other things he has said:
  1. Two 18 V packs in series are 30 to 42 V. The RoboClaw 2x15A is listed
     at 34 V maximum (Pololu, goBILDA, ServoCity listings), and Basicmicro
     warns that a full battery and braking spikes both count.
  2. In series, pulling one pack opens the circuit, so the computers lose
     power too unless each pack has its own isolated converter.
  3. "No 40 V for now" (earlier the same day).
  On one bus the controllers see 15 to 21 V, inside the "24 V" he expects.
- 2026-11-30 (ours): with X-drive motors pointing at the centre, two packs
  side by side at the back do not fit at motor height. Sketch 3 puts one pack
  on each side between the wheels, pulled out sideways, and the controllers,
  micro and Pi on a tray above the motors. Motor size is a guess (80 x 36).
- 2026-11-30 (Eric): drawings are given as **PNG** (or a served page), not SVG.

- 2026-11-30 (Eric): **side by side (one bus) is agreed.** Pack orientation
  corrected: the pack slides in from outside toward the centre, latch on the
  outside, mounted upside down on a mount fixed to the base. So its long
  (slide) axis points into the robot, not along the side.
  Ours, in sketches v4: one pack per side, end on, mount on the base floor
  (15 thick, a guess). End on, a pack reaches 113 into the base, where the
  X-drive motors converge, so the base grew from 300 to **350 long**. This
  fit depends on the motor length, guessed at 80. If the real motors are
  longer the packs do not fit between them, and the ways out are a longer
  base, a deck about 25 higher with the packs above the motor ends, or
  shorter motors. To settle: measure the motor, and look at a real Makita
  mount.

- 2026-11-30 (Eric's question): must an X-drive be an X? What about a square
  with one wheel per side, like a **pinwheel**? Ours: it works, as long as
  each wheel sits toward one end of its side (at the middle of the sides the
  robot cannot turn). It is an X-drive turned 45 degrees: straight ahead it
  has the wheel's own speed (the X has 1.4 times that) and two wheels
  pushing. The motors lie along the edges, which frees a 160 square of floor
  in the middle of a 300 square, enough for both packs and the controllers.
  But every side is then walled in by a wheel and a motor: the opening is 39
  and a pack needs about 83 to slide through, so side loading needs a 350
  square (motors guessed 100 long), or packs loaded from below or above.
  [Sketch 4](sketches/4_pinwheel.png). Not decided.

- 2026-11-30 (Eric): **the X-drive is under review.** The test bed is having
  a hard time on the uneven garage floor, so Eric asked what else there is
  short of swerve. His idea: six wheels, three per side belted together,
  rubber traction wheels in the centre and omni wheels at the four corners.
  (Ours) That is a known FRC and VEX layout. It turns about the centre axle
  with almost no scrub, drives all six wheels, and needs two motors and one
  two-channel controller. It cannot move sideways. The centre wheels take the
  middle of each side, so the packs would slide in from the back. The centre
  pair must stay loaded: a small centre drop (about 3 mm, a guess) or one end
  pair on the rocker. [Sketch 5](sketches/5_six_wheel.png). Not decided.

- 2026-11-30 (Eric): **six wheels, two motors, two belt loops per side.** One
  motor per side on the centre (traction) wheel; one belt loop from the
  centre axle to the front wheel and one to the rear wheel. Not one belt
  along the whole side, which would need a double-sided belt or chain and a
  tensioner. This replaces the X-drive for now.

- 2026-11-30 (Eric): **the parts on hand.** Motors: goBILDA 5202-0002-0019
  (also marked Modern Robotics 5000-0002-0001), 12 V planetary. From the
  goBILDA spec sheet: 19.2:1, 312 RPM no load at 12 V, stall 24.3 kg.cm at
  9.2 A, body 116.5 long and 37.5 across, 6 mm D shaft 24 long, four M4
  holes on a 16 mm square in the face, 420 g, encoder 537.7 pulses per
  output turn. Wheels: fixed wheels and omnis of the same diameter, about
  102 (Eric measured 101 to 103). (Ours) 312 RPM on a 102 wheel is about
  1.7 m/s. These are 12 V motors and the pack bus is 15 to 21 V, so the
  motor controller must cap its output at 12 V.

- 2026-11-30 (Eric): **the base is folded aluminium plate.** Routed score
  lines, folded by hand, joints TIG welded where needed. Stock in 24 in
  pieces with 3 in folded on each side. About 11 gauge, 8 gauge at most.
  Two main parts: a bottom plate that folds up to make the inner walls the
  motors bolt to, and a larger top plate over it that folds down to make the
  outer walls for the wheels, like the inner and outer rails of the AndyMark
  AM14U chassis. Motors bolt by their face to the plate, with a thicker
  piece behind if needed. Only the base is being designed; the top is a
  bought rack.
  (Ours) Mock-up in [Sketch 6](sketches/6_frame.png). The lid is a 24 in
  square with 3 in flanges, which leaves exactly 18 in (457) outside. We
  folded all four sides of the lid down, and gave the tray walls an 80 high
  wall plus a 20 lip bolted to the lid; both are our additions. Not solved:
  the motor shaft (24 long) needs a coupler to an axle that carries the
  centre wheel; each axle's two bearings sit in two different parts and
  must be lined up by tabs or pins. 11 gauge taken as 2.3 mm, from memory.

- 2026-11-30 (Eric): **maybe two 10-inch racks, front and back.** The rear
  one without its bottom shelf, so the packs can come up through it. (Ours)
  Two 280 x 200 footprints are 400 long and fit on the 457 lid. The packs
  then sit under the rear rack and come out through a hole in the lid. This
  replaces "slide in from the outside, latch outside". Height is unchanged.

- 2026-12-01 (Eric): **how the folds and bearings are located.** The router
  cuts a channel along each fold line, so the folds land at an exact place.
  Holes are tight on one part and have some slop on the other, held by the
  friction of several bolts. Every axle runs in a pillow block at each end.
  The blocks bolt to a threaded plate that can move a little, which lets the
  belts be tensioned and lets the axle pull its two bearings into line.
  (Ours) This answers the bearing alignment worry above. Suggestions, not
  decided: keep the centre axle on tight holes, since the motor is on it and
  its two belts pull opposite ways, and adjust only the front and rear
  axles; make the slop a slot along the robot, not an oversize hole, so the
  axle height (and the centre drop) cannot drift; add a push screw behind
  each sliding block, so belt tension does not rest on friction alone and
  both ends of an axle move the same amount. The outer pillow blocks sit
  inside the wheel channel, so the 60 channel will grow by their thickness.

- 2026-12-01 (Eric): **maybe goBILDA channel in place of the folds.** The
  1121 series low-side U-channel, 18 hole, 456 long (1121-0018-0456, $20.99,
  154 g). The plates are then only cut, not folded, and the channels are the
  walls: rivets on one plate, screws on the other, no welding.
  (Ours) From goBILDA's CAD file the channel is 48 wide with 2.5 walls, with
  4 mm holes and 14 mm bearing holes; the side height is about 12 from
  memory, not checked. Stood on edge it makes a wall only 48 tall, against
  the 80 the folded tray has, so the lid would sit about 76 off the floor
  and the 102 wheels would come up through slots in it. The racks are 280
  wide and sit between the wheel rows, so that works. Gains: bearings and
  motor faces fit the channel's own holes, so no pillow blocks, doublers or
  alignment work. Costs: the axle spacing is fixed by the hole pitch, so
  belts must match it; all holes are on one line, so there is no built-in
  centre drop. **Dropped the same day (Eric): back to folded aluminium.**

- 2026-12-01 (Eric): **side pods replace the tray and lid.** The sketch 6
  frame put the motors on one sheet and the outer bearings on another, so it
  could not be taken apart sensibly. New rule: the outer bearing, the inner
  bearing and the motor mount of a side are all on one folded sheet, and
  that sheet is a unit of its own. Each wheel channel is a U, open side up,
  walls at least 70 high, with flanges at the top riveted to a flat top
  plate. The floor of the U has openings for the wheels, so they come out
  from below. A separate flat bottom panel is screwed on; turning the robot
  over and removing it gives access to the motors and electronics. The rack
  bolts to the top plate. Axle holes are cut small, then drilled through
  both walls after folding, to line them up.
  (Ours) Mock-up in [Sketch 7](sketches/7_pods.png): pod 77 wide, walls 80,
  flanges 20, blank 457 x 277 with four folds and no welds; both bearing
  blocks of an axle sit inside the channel (Eric), guessed 8 thick; both flanges
  turn toward the middle so nothing passes 457. Sketch 6 is superseded. Not
  solved: with the top plate riveted on, belts and pulleys can only go in
  through the floor slots; fixed axle holes give no belt adjustment; the
  motor shaft still needs a coupler.

- 2026-12-01 (Eric): **a third frame idea: shell plus inner baffles.** One
  sheet makes the top (or the bottom) with its sides folded, and those sides
  carry the outer bearing blocks. The inner motor mount is a separate folded
  baffle, a Z or a C, possibly thicker than the shell. A third flat piece
  closes the other face.
  (Ours) Mock-up in [Sketch 8](sketches/8_baffle.png), drawn with the shell
  as the top: 24 in square, four 3 in sides folded down; a Z baffle per
  side in 8 gauge, 452 x 124, top flange riveted to the shell; a flat bottom
  panel screwed to the baffles' lower flanges. The wheels, belts and pulleys
  are open from below, which removes the belt access problem of sketch 7.
  The two bearings of an axle are on two parts again, but shell and baffles
  are riveted for good, so they act as one unit. Sketch 7 and sketch 8 are
  both open; not decided.

- 2026-12-01 (Eric): **sketch 8 "is looking good"; make a 3D model of it.**
  Model: `cad/base.scad` (OpenSCAD, one `show` piece at a time), built by
  `bash cad/build.sh` into the garage 3D viewer at `viewer/nextgen_base.html`
  in the repo root. Serve the repo root (`python3 -m http.server 8773`) and
  open http://127.0.0.1:8773/viewer/nextgen_base.html. Check pictures land
  in `scratch/base_*.png`. It is a mock-up: sheet parts have square corners
  and no bend allowance, and the wheels, blocks, pulleys and racks are
  stand-ins. From the model: deck top 109.3, shell lower edge 33.1, bottom
  panel 348.6 x 451.6 at 25.7 above the floor, 69 between the motor tails.

- 2026-12-01 (Eric): **use the real wheel CAD; all axles on one line.** The
  omni is the goBILDA 96 mm Omni Wheel, 14 mm bore, 50A (3624-0014-0096,
  $21.99, 119 g). The drive wheels are 103 across (Eric), so all six axles
  go on one line and the diameters give the height difference. This replaces
  "omnis the same diameter" and the guessed 3 mm drop above.
  (Ours) The omni's STEP is in `../vendor/gobilda/`: 96 across, 24.4 wide.
  Axles at 51.5 put the omnis 3.5 above the floor. Model v2: deck top 108.3,
  shell lower edge 32.1. The omni has a 14 mm bore, so it needs a hub to go
  on an axle. The drive wheel's part is not identified; it is still a plain
  103 x 30 cylinder in the model. The viewer uses a thinned copy of the omni
  mesh (`../tools/decimate_stl.py`).

- 2026-12-01 (Eric): **packs slide out of the back, and show.** They sit
  right at the back, slide out horizontally, and the whole pack is visible
  from behind. Eric supplied the pack's CAD (Makita LXT 18 V 5 Ah, copied to
  `../vendor/makita/`) and a picture of the bought holder; the holder's deck
  adds about 18 to the pack's height. This replaces "up through a hole in
  the deck under the rear rack", so the rear rack keeps its bottom shelf.
  (Ours) From the CAD the pack is 116 x 75 x 65.6, so pack plus holder is
  83.6 tall. To fit that, the deck's underside went up to 110 (deck top
  112.3) and the bottom panel down to 23.7 above the floor. Model v3 hangs
  the holders under the deck, rails up, which is our pick and differs from
  the earlier "upside down on the base": bolted to the bottom panel, the
  packs and their wiring would come away with the panel. The rear side of
  the shell has a 170 wide opening below the holders. Robot height is now
  about 443 with one 4U rack and the lidar.

- 2026-12-01 (Eric): **timing pulleys: 30-tooth XL, bolted to the wheels.**
  Like the STL Eric supplied (`../vendor/pulley/stl/Imperial-XL-30T.stl`)
  but without its large collar; probably a hub pulley of the ServoCity kind
  (https://www.servocity.com/timing-hub-pulley/).
  (Ours) From the STL: 55.6 over the flanges, 20.5 wide without the collar;
  pitch diameter 48.5. A pulley on each face of the centre wheel makes the
  wheel channel 91 wide (it was 72), so the bottom panel is 270.6 wide and
  the motor tails are 31 apart. The pulley flange is 23.7 above the floor.
  The baffle became a C, both flanges toward the middle, because a flange
  under the pulleys would hit them. The omnis are 24 wide against the drive
  wheel's guessed 30, so their pulleys need a 3 spacer.

- 2026-12-01 (Eric): **real motor CAD in the model.** goBILDA's STEP for
  5202-0002-0019 is in `../vendor/gobilda/` (downloaded from
  https://www.gobilda.com/content/step_files/5202-0002-0019.zip). It
  matches the spec sheet: 116.7 behind the mounting face, 37.5 across,
  shaft 24. Model v4. The viewer pages now have a "Next-gen base" tab
  (`../viewer/template.html`), so the base can be reached from the others.

- 2026-12-01 (Eric): **maybe buy AndyMark AM14U plates for the rails.**
  End plate am-3920 (https://andymark.com/products/am14u-family-end-plate):
  $37, 5052 aluminium 0.125 in thick, 31 in long, 3.34 in high, flanges
  1.375 and 2.125 in, 2.3 lb, 0.201 in holes on a 1/2 x 1 in spacing.
  Cross plate am-3974
  (https://andymark.com/products/am14u-family-cross-plate): $39, same
  material and thickness, 24 in long, 2.935 in high, 2.5 in overall width,
  1.35 lb. Both in stock on 2026-12-01.
  (Ours, corrected the same day from AndyMark's layout prints, which are on
  each page's Documentation tab; copies and the STEP files are in
  `../vendor/andymark/`.) The end plate is a C: 3.34 in (84.6 in the STEP) over the
  outside of its flanges and 3.080 in (78.2) between them, flanges 1.375 in (34.9) and 2.125 in (54.0) on the same side, 0.13 thick,
  31 in long, 0.210 holes at 0.5 in along both flanges. The cross plate is a
  Z: web 2.935 in (74.5), flanges 1.000 in (25.4) and 1.750 in (44.5) on
  opposite sides, 0.13 thick, 22 in long on the print (the page says 24),
  0.210 holes on a 1 in grid in the web and a 1.125 in hole in its middle.
  Each plate gives one 18 in rail. The cross plate is the Z baffle of
  sketch 8 ready-made, but 74.5 high against the 84 the model had, which
  was set by the pack plus its holder (83.6).

- 2026-12-01 (Eric): **the packs hang from the top plate, through the
  bottom.** The holder bolts to the top plate. Cut out the bottom panel and
  let the pack hang down: to grip a pack your hand has to get round it, so
  having it open from below is better. This settles where the holders go
  and removes the pack as the thing that sets the frame's height.
  (Ours) Model v5: each baffle is a bought am-3974 cross plate cut to
  451.6, short flange up and toward the wheel (riveted to the deck), long
  flange down and toward the middle (takes the bottom panel). For the motor
  to clear that bottom flange (3.1) the deck's underside came down to 101,
  deck top 103.3, so the two 103 drive wheels get a slot each in the deck.
  The cut comes off one end of the plate so its 1.125 in hole lands 53.6
  ahead of the motor; centred, the hole would take out the motor's two upper
  screw holes. Packs: underside 17.4 above the floor, bottom panel cut out
  170 x 128 at the back. Bottom panel 24.2 above the floor. Robot height
  about 434 with one 4U rack and the lidar. The shell is still folded; what
  the end plate is for is not settled.

- 2026-12-01 (Eric): **maybe the end plates as the outer rails, instead of
  bends.** (Ours) Modelled as v6, and it works: an am-3920 end plate each
  side, cut from 31 in to 18 in, web outside, both flanges inward. Short
  flange (34.9) on top, riveted to the top plate; long flange (54.0)
  underneath. The top plate is then flat and nothing in the frame is
  folded. Costs: the long flange lies where the wheels are, so it needs
  three notches about 20 deep and 85 to 95 long; it rides 16.4 above the
  floor, the lowest part of the frame; the outer pulley had to move 3 in
  from the rail so the drive wheel clears the top flange (1.8), which makes
  the channel 94 and leaves 23.5 between the motor tails; the front and back
  of the frame are open. Bought frame parts: 2 end plates and 2 cross
  plates, $152 before shipping. Not decided.

- 2026-12-01 (Eric): **could the end rails be flipped, and the wheels moved
  down a little, to avoid the notches?** (Ours, worked out in numbers, not
  modelled.) Flipped, the short flange (34.9) is underneath and stops 1.8
  short of the wheels, so no notch; the long flange (54.0) is on top and
  must clear the 103 wheels, which puts the rail at about 23.6 to 108.2
  above the floor and the top plate's underside at 108.2 (it is 101 in v6).
  Two things then collide. (1) The 30-tooth pulleys are 55.6 over their
  flanges and reach down to 23.7, but the rail's bottom flange now reaches
  up to 26.8 under the outer pulleys. Pulley flanges of about 46 or less
  clear it: 24 teeth or fewer, by our estimate from the 30-tooth STL.
  (2) A cross-plate baffle hanging from a top plate at 108.2 puts its
  bottom flange 1.3 into the motor's gearbox. An end plate used as the
  baffle (a C, 84.6) clears the motor by 8.7. So: four end plates ($148),
  outer ones flipped, pulleys of 24 teeth or fewer on the outer loops, and
  there are no notches and no slots in the top plate; packs 24.6 above the
  floor. Also found: the motor is only 32 across for its first 41.8 (the
  gearbox), which is the part over the cross plate's flange, so in v6 the
  top plate could go up to 105.5 and lose its wheel slots. Not decided.

- 2026-12-01 (Eric): **smaller pulleys are fine; build the flipped-rail
  version.** (Ours) Model v7. Outer rails: am-3920 end plates, long flange
  on top 2 over the drive wheels, short flange underneath 23.6 above the
  floor and 1.8 short of the wheels. No notches, and no slots in the top
  plate. Top plate underside 108.2, top 110.5. Outer belt loops (centre to
  front): 24-tooth pulleys, drawn as the 30-tooth STL shrunk to 0.8, a
  stand-in; they must be 46 or less over the flanges. Inner loops stay
  30-tooth. One change from what we proposed: the baffles are still am-3974
  cross plates, not end plates. End-plate baffles have a 54 flange that
  runs into the pack holders at the top or the packs at the bottom. The
  cross plate fits if a 1/8 x 1 in flat bar goes between its top flange and
  the top plate, which drops it 3.2 so the gearbox clears its bottom flange
  by 1.9. Bottom panel 28.2 above the floor, packs 24.6, robot about 442
  with one 4U rack and the lidar. Frame parts to buy: 2 end plates, 2 cross
  plates ($152), plus two 18 in lengths of 1/8 x 1 in flat bar.

- 2026-12-01 (Eric): **the base plate goes all the way across the bottom,
  with holes cut in it.** (Ours) Model v8. The base plate is the full 457.2
  square, 21.3 above the floor, with a hole for each wheel (38 x 101 for the
  drive wheels, 32 x 92 for the omnis) and the 170 x 128 cut-out under the
  packs. Rails and baffles both stand on it. The baffle is 10.0 shorter
  than the rail, so the bar between its top flange and the top plate is now
  3/8 x 1 in (9.5) plus a 0.5 shim, not 1/8 in; the gearbox clears the
  baffle's bottom flange by 8.7. A 30-tooth pulley's flange would touch the
  base plate (0.1 gap), so all pulleys are now 24-tooth. The wheel channels
  are no longer open underneath: belts and pulleys are reached through the
  wheel holes or by taking the base plate off.

- 2026-11-30 (Eric): **wheels out to the edges of the FTC envelope.** The
  rule, from the 2025-2026 (DECODE) Competition Manual, R101: the robot must
  start "fully self-contained within an 18 in. (45.70 cm) wide, by 18 in.
  (45.70 cm) long, by 18 in. (45.70 cm) high volume". R103: no weight limit.
  The 2026-2027 manual could not be read (PDF), so check it before relying
  on this. Source: https://ftc-resources.firstinspires.org/ftc/archive/2026/game/cm-html
  Sketches v5: the base is the full **457 x 457** square, wheel centres 48 in
  from each side (a 96 x 30 wheel at 45 degrees then just touches the
  envelope). Height stays about 450 (base 120, rack 274, lidar 57), inside
  the 457 limit by about 6. This replaces the 300 and 350 long bases, and
  removes the packaging problems: the packs slide in from the sides with
  room to spare beside the motors (even 110 long ones), and the controllers,
  converters, micro and base Pi go on the floor at the back, so no tray above
  the motors.

## Open questions for Eric
1. Is the rocking pair the front?
2. Which motors and wheels? (Sizes in the sketches are guesses.)
3. A 457 square will not pass through gaps the 300 test bed fits. Is that
   acceptable in the garage?

## Sketches (2026-11-30, v5)
Concept sketches, not drawings: sizes are round guesses, nothing measured.
Redraw with `python3 tools/sketches_svg.py` (PNGs in `sketches/`, SVG
sources in `sketches/svg/`).

1. [Power](sketches/1_power.png)
2. [Side view](sketches/2_side.png)
3. [Base from above](sketches/3_base_top.png)

Six-wheel base (2026-11-30): [from above and the side](sketches/5_six_wheel.png),
[side pods, the current frame](sketches/7_pods.png),
[tray and lid frame, superseded](sketches/6_frame.png). Sketches 2 and 3
still show the X-drive; sketch 5 still shows the tray and lid.

Still to draw: the interface page (bolt pattern, 12 V and Ethernet
connectors).
