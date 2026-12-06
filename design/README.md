# X-Drive robot: physical design

Printed parts for the X-drive FTC robot. Follows the garage
[CAD guidelines](http://robot-garage.home/cad-design-projects/guidelines).

## Layout

| Path | What |
|---|---|
| `photos/` | Photos of the real robot. `python3 photos/server.py` serves a phone upload page on port 8765. Comparison pages: `python3 -m http.server 8772` from `design/`. |
| `vendor/<brand>/*.STEP` | Official vendor CAD, downloaded unchanged. |
| `vendor/<brand>/stl/` | STL conversions for OpenSCAD `import()`. Rebuild: `/Applications/FreeCAD.app/Contents/Resources/bin/freecadcmd tools/step_to_stl.py` |
| `vendor/rev/PINOUT.md` | REV Expansion Hub (REV-31-1153) ports: pin order, voltage and current limits, how to hook things up. REV's diagram is `vendor/rev/hub_pinout.png`. Read it before wiring anything to the hub. |
| `assembly/frame.scad` | Whole frame mock-up: chassis (guessed), verticals, sockets, brackets, crossbars, shelf. |
| `viewer/` | 3D viewer build (garage 3D Viewer Reference): `bash design/viewer/build.sh` writes `viewer/frame.html` at the repo root. Serve the repo root (`python3 -m http.server 8773`) and open http://127.0.0.1:8773/viewer/frame.html |
| `tools/` | Build scripts. |
| `scratch/` | Renders and comparison pages (generated). |
| `next-gen/` | Notes, research and CAD for the next-generation robot (mobile base plus tower). Start at [next-gen/README.md](next-gen/README.md). |

## Parts identified on the robot (2026-11-21)

From photos `photos/beam1..5.jpg` (renamed by Eric from the first upload).

| Photo | Part | Source of CAD |
|---|---|---|
| beam1, beam5 | **TETRIX MAX Channel** (Pitsco), 32 × 32 mm U-channel. Verticals are 288 mm (39068): Eric measured 11 5/16 in = 287.4 mm. | `vendor/tetrix/39065…39069_TXM-*Channel.STEP` ([Pitsco](https://www.pitsco.com/products/tetrix-channels)) |
| beam2 | **goBILDA 1120 Series U-Channel** face (48 mm wide). Length not yet known. | `vendor/gobilda/1120-0005-0144.STEP` (5-hole, 144 mm, as pattern reference) ([goBILDA](https://www.gobilda.com/1120-series-u-channel-5-hole-144mm-length/)) |
| beam4, beam3, 084000-Motorangle | **goBILDA Yellow Jacket 312 RPM planetary motor** (label visible), mounted on a bent plate with the goBILDA hole pattern. The bent plate's part number is not identified yet. | not downloaded yet |
| beam4 | Omni wheel, double row of rollers. Brand and size are not identified yet. | not downloaded yet |

Also downloaded for reference: goBILDA 1121 Low-Side U-Channel and 1143 Mini
Low-Side U-Channel (5-hole). They were not seen in the photos.

## Hole patterns (read from the vendor STEP files with FreeCAD, not measured)

### TETRIX MAX channel
- Outside 32 × 32 mm, wall 2.0 mm, open U. Pattern is the same on the top and both sides.
- Along the centreline: Ø8.0 holes every 16 mm (first at 16 mm from the end) and
  Ø3.7 holes every 16 mm between them (at 8, 24, 40 …).
- At 16, 80, 144 … mm (every 64 mm): **8-hole "flower"**, 8 × Ø3.7 on a 16 mm PCD
  (at 0°, 45°, 90° … around the Ø8 hole).
- At 48, 112 … mm: **4-hole cross**, Ø3.7 at ±8 mm across the face (plus the centreline ones).
- Ø4.0 holes 2 mm from each end, 14 mm off centre, on the sides.
- Screws: TETRIX uses #6-32 socket head screws (Ø3.7 clearance).

### goBILDA 1120 U-channel
- Outside 48 × 48 mm, wall 2.5 mm.
- Ø4.0 holes on an 8 mm grid; Ø14.0 bore holes every 24 mm on the centreline,
  with slots and diagonal holes (16 mm PCD) round them.
- Screws: M4 (goBILDA standard).

## Decisions (dated)

- 2026-11-21: Verticals are TETRIX 288 mm channel (Eric measured 11 5/16 in).
- 2026-11-21: Beam socket uses the **collar** (v0 option A). Plug-only rejected.
- 2026-11-21: The bent motor plate is a goBILDA part (Eric); part number still to find, better photo coming.
- 2026-11-21: Socket foot = floor + tab along the top of the motor arm (Eric's clay, photo 083345).
  Hold-down: reuse the two existing screws on top of the arm at the wheel end, lengthened by the tab
  thickness (our proposal). It only needs to "not shift around"; it isn't knocked about much (Eric).
  Bolting up through the floor under the beam is possible but hard; left out for now.
- 2026-11-21: Shelf brackets clamp on the verticals (Eric's clay, photos 0848–0849).
- 2026-11-21: Brackets must slide on from the side, not over the top, so one can be swapped with the frame built (Eric).
  Print and try both: collar with the back cut off ("open_back") and plug only ("plug"). Eric thinks the plug alone is enough.
  The ledge therefore comes off the channel's open side, so the verticals' open sides face into the frame.
- 2026-11-21: Open side of every vertical faces across the robot to the opposite vertical; ledges point inward
  (Eric; photo 085928-Bracket-top). Socket v1 corrected to match (web outboard; arm at channel +X+Y).
- 2026-11-21: The same bracket also goes at the top of each vertical, under the crossbar (photo 085928).
  The crossbar looks like a goBILDA 1121 Low-Side U-Channel (48 × 12), not yet confirmed.
- 2026-11-21: Shelf ledge left plain; holes drilled to suit whatever shelf is used (Eric).
- 2026-11-21 (future, not planned yet): some brackets could be a metal-casting project. The bottom one
  would need the collar removed for that (Eric).
- 2026-11-21: The bent motor plate is goBILDA **1108-0002-0003** (1108 Series Flat Pattern Bracket 2-3), 8 per robot:
  a top and a bottom plate on each wheel arm (Eric). Outline from the STEP: `vendor/gobilda/1108-0002-0003.outline.json`.
  Socket footprint: on the top bent plate, from the chassis-plate edge (through the inner arm's Ø14 hole) toward the bend
  (`tools/bent_plate_svg.py`); waiting for Eric to confirm.
- 2026-11-21: Socket v3 (Eric's annotated drawing): the foot is the whole bent-plate outline; the part over the
  chassis end flat steps up by the flat's thickness (STEP 2.5 mm; Eric said 2.3). Screws through the foot into
  existing plate holes: the 2 motor screws at the wheel end and 4 screws joining the plate to the end flat
  (lengthen them), plus 4 wheel-arm holes to punch through. Generated plate data: `lib/gobilda_1108.scad`
  (`tools/make_1108_lib.py`), checked against the STEP's real holes.
- 2026-11-21: Chassis drawing v2 approved (`tools/chassis_plan_svg.py`): two 1120-0011-0288 rails along y, 238 across
  their outsides (M), open sides OUT; a 1123-0048-0240 flat (48 wide, M) across EACH end; beam centres 280.6 across,
  240 front to back (M). Bent plates sit inside the rails (top one under the top flange); inner arms run across.
- 2026-11-21: Socket v4: open side faces the flat's end edge, web faces the bend; the foot steps up 5 mm over the
  rail flange + flat (two plates, Eric). One web bolt only (the other is under the gusset). frame.scad v3 to match.
- 2026-11-21: Chassis frame also uses goBILDA 1123-0043-0240 pattern plates (43 × 240) and two 1120-0011-0288
  U-channels (288 mm) (Eric). STEPs in `vendor/gobilda/`. Frame photos to come (labelled "frame").
- 2026-11-21: Frame has four verticals (front and back). About 8 brackets, about 2 shelves. Shelf material not chosen yet (Eric).
- 2026-11-22: Lidar is a Slamtec RPLIDAR C1 (datasheet v1.1 fig. 4-1: base 55.6 sq, 41.3 tall, 4 x M2.5 on a 43 square,
  max 4 mm into the lidar, scan plane 29.8 above its bottom). Eric: a base plate bigger than the lidar, lidar screwed on from
  below, plate bolted down from the top (LEGO-spaced, holes chosen later); a 9 x 9 LEGO-unit deck above it for Wi-Fi
  antennas on very narrow fins (0.5 to 1 mm) lined up with the lidar's axis. v1: 11 x 11 base, 4 diagonal fins 0.8 thick
  for +-6 around the scan plane and 3 thick elsewhere; pavilion is a separate print, 2 x 6-32 per foot up from under the base.
- 2026-11-28: Lidar pavilion v2 (Eric, after the v1 print): LEGO holes are the Part Designer printed fits (wiki rule; copied
  into `lib/lego_pd.scad`), plates one cell (7.6) thick, the cone on the TOP face. Both parts print upside down, so the M2.5
  head pockets open upward (v1's were unsupported ceilings). Feet are glued, not screwed: one peg per foot in the base's
  corner pin hole. Lidar screws are now M2.5 x 8. Section picture: `scratch/lidar_mount/section_holes.png`.
- 2026-11-28: Lidar pavilion v3 (Eric): not glued either. Each foot is held by one LEGO 2L friction pin, through the base
  pin hole at (+-32, +-32) into a blind Part Designer pin hole up into the foot. (+-40, +-40) was too far out: the flare
  there is too thin for an 8-deep hole. Technic.scad vendored in `lib/Technic.scad/` (MIT) for the pin model.
- 2026-11-28: Lidar pavilion v4 (Eric): four pin holes per foot, over the four base holes it covers ((+-32/+-40,
  +-32/+-40)), 16 LEGO 2L friction pins in all. The foot is now a solid 15.2 square block, 9 tall (a pin depth + 1),
  that then flares into the fin.
- 2026-11-28: Lidar pavilion v5 (Eric, after the v4 print): the one-piece pavilion printed badly (feet at the top of tall
  fins, pin holes too rough for the pins) and cracked along the layer lines. Now in pieces (`lidar_legs.scad`, idea 2 of
  `scratch/lidar_mount/idea*.png`): four legs printed flat on their sides so the print lines run along the leg, glued by
  tabs into four printed feet (15.2 sq x 14, slot face on the bed), each foot on the v4 base by four 2L pins. The 0.8 neck
  is cut from the top face only so the bed face is flat (Eric: no unsupported thin spot), and the leg is shifted 1.1 so
  the neck stays centred on the diagonal. Top tabs glue into slots in a new deck (same 73 holes as v4; printed 2026-11-29).
- 2026-11-29: Tag hat (Eric): a flat 71.6 sq x 1.5 plate for an AprilTag that sets on the pavilion deck. Plain pegs,
  4.6 dia x 3.5 (Eric's numbers; no collar), drop into the deck's pin holes (4.95 bore) and do not snap, so it lifts off.
  The deck's missing holes by the leg slots are not symmetric, so the hat also skips their mirror images: the peg pattern
  is square and symmetric (Eric). Four pegs only (Eric), at (+-24, +-24), our pick. Printed upside
  down, tag face on the bed.
- 2026-11-29: Top plate (Eric, photos `Top-20261129-1137*-Topplate-mounting`): an aluminium plate on the vertical tops,
  8 M4 button heads into the top brackets (drilled with `plate_template`), and five 11 x 19 LEGO plates on it in a cross
  (three in a row across the plate's short side, one more each end, turned 90), centred on the white centre mark.
  8 screws through LEGO holes: the row's two end plates at their outer corner holes, the two turned plates at the third
  hole in from their outer corners; 4 fitted, 4 holes still empty (straight across each plate, Eric's marked-up drawing).
  Drawing: `tools/top_plate_svg.py` -> `scratch/top_plate/plan.svg`. In `assembly/frame.scad` v7 it replaces the two
  placeholder crossbars. Read off the photo, not measured: plate about 308 x 273 (the model's verticals are 312.6 x 272
  outside, so the plate screws sit 2.3 off the modelled ledges), thickness 3.2 guessed. Which end is the front is not known.
- 2026-11-29: Second shelf (Eric): the same outline as the top plate, out to the edges, with the corners cut out for
  the verticals: a 33 x 33 notch per corner (vertical 32 + 1, our pick) and the top plate's two 4.5 holes per corner
  (52.3 from the side edge, 6.5 and 25.5 from the end edge), on the shelf brackets. `assembly/frame.scad` v8.
  Paper template, two US Letter pages at full size, one per half:
  `uv run --with reportlab python tools/shelf_template_pdf.py scratch/shelf/shelf_template.pdf`.
  Each page is laid on its own side edge. The page cannot print the last 5 mm at the plate's ends (273 wide on a
  279 page), so it carries a line 5 mm in from each end instead.

## Parts

| Part | File | Status |
|---|---|---|
| Beam socket | `parts/beam_socket/beam_socket.scad` | v1 concept; tab sizes guessed (A–F on `scratch/beam_socket/plan.svg`) |
| Shelf bracket | `parts/shelf_bracket/shelf_bracket.scad` | v1: open_back and plug variants, STLs ready to try |
| Lidar pavilion | `parts/lidar_mount/lidar_mount.scad`, `lidar_legs.scad` | v5: v4 base plate kept; legs + feet printed 2026-11-28, deck printing 2026-11-29. Viewer `viewer/lidar.html` still shows v4 |
| Tag hat | `parts/tag_hat/tag_hat.scad` | v1, STL ready, not printed. Pictures: `scratch/tag_hat/` |
| Phone holder | `parts/phone_holder/phone_holder.scad` | v2 drawn 2026-12-05, STL ready (`stl/phone_holder.stl`), not printed. In `viewer/frame.html` |
| OTOS mount | `parts/otos_mount/otos_mount.scad` | v4 printed 2026-11-29 (verlet, yellow); v5 drawn, waiting for Eric's check. Viewer `viewer/otos.html`. Page: `scratch/otos_mount/index.html` |

Build all STLs and run the fit checks: `bash tools/make_parts.sh` (STLs go in `parts/*/stl/`).
- 2026-11-29: Pi case plate (Eric): an 11 x 9 LEGO plate, one cell thick, for a CanaKit Raspberry Pi 5 case, which
  overhangs it. Eric's numbers: two case holes about 3.5 dia, about 55 apart; M3 screws stick out 6.5 below the case;
  nut 5.5 (read as across the flats). The screws go through the plate into nuts held in hex pockets in the bottom face
  (5.8 across flats x 4 deep, 3.6 of plastic above the nut: our picks). Printed upside down: pin-hole cone on the case
  face (the bed), pockets open upward. Screws on the centre row along the 11-hole direction (our pick, not confirmed);
  4 pin holes left out beside them. `parts/pi_case_plate/`, drawing `scratch/pi_case_plate/drawing.png`.
- 2026-11-29: OTOS mount (Eric; photos `Otos-20261129-15*-Otos-mount`, copied from the photos.home x-drive project).
  SparkFun Optical Tracking Odometry Sensor. Eric's numbers: board holes 3.5 dia, 20 apart on centre; board 1.5 thick;
  lens 1.5 off the board on the floor side; Qwiic connectors 3.1 off the other side; sensor at least 10 above the floor.
  It cannot go at the front (the expansion hub fills it, mini USB sticking out); Eric: behind a wheel, next to the motor
  on the angle, or on the plate / C channel, working round the bolts there. v1 (our pick of the three): a printed slab
  under a BOTTOM bent plate's wheel arm, 2 x M4 button heads up through the arm's two holes 16 on the bend side of its
  big hole (16 either side of centre) into nyloc nuts beside the motor; four posts down, board on their ends with
  4 x M3 x 8 into 2.8 printed holes, sensor down, centred under the arm's big hole, turned 45 so its X / Y are square to
  the robot. The same part fits all four corners; the model has it front right (our pick).
  NOT MEASURED: floor to the underside of the bottom bent plate, 26.5 from the mock-up (96 wheel, itself a guess); the
  slab thickness (4.5) follows from it with the lens 15 above the floor (our pick). Not confirmed: that those two holes
  are free on the real plate; the 10 to 27 working range (from memory of SparkFun's guide); the 25.4 board outline.
  Eric's STL (`~/Downloads/Sparkfun OTOS Optical Flow Mount.stl`) is a LEGO-beam mount for the same board (55.6 x 47.6 x
  7.6, four pegs 20 apart, window under the sensor); looked at for the board pattern, not used.
- 2026-11-29: Expansion hub (Eric's tape: about 144 across the front, 104 deep; photos 150713, 150722). REV's own STEP
  `vendor/rev/REV-31-1153.STEP` (143 x 103 x 29.5) replaces the box in `assembly/frame.scad` v9: top up, mini USB to the
  front, motor / battery end on the robot's left (photo 150836), plus a stand-in USB plug (size guessed). Its position
  front to back is still the old guess. STL made with a coarser mesh than `tools/step_to_stl.py` (0.2 linear, 0.5 angular).
- 2026-11-29: OTOS mount, Eric's answers: floor to the underside of the bottom bent plate is **23** (measured); the two
  M4 holes are free; the board need not be square to the robot ("the only thing you need to know is which way it's
  aligned"), so it is square to the bent plate, 45 to the body. Lens now 12 above the floor (our pick), slab 4.0, part
  34 x 40 x 8. The wheel stand-in in `assembly/frame.scad` is 89 dia, which follows from the 23 if the axle is at mid
  rail height (not measured). Open: how far the motor's two screws stick down at the arm's wheel end (slab edge 4.5,
  board corner 4.7 from their centres).
- 2026-11-29: OTOS mount v2 (Eric): only about 1 mm of plastic under the bent plate, not 4 ("you're wasting some
  space"), and no screws in the board: plastic rivets. Each post is a shoulder larger than 3 that the board rests on
  (off the slab by the Qwiic connectors' 3), then a pin "somewhat less than 3" through the board hole, 4.5 long, so 3
  past the board, melted down. Ours: pin 2.8, shoulder 6 dia x 3.5, and two ribs (3 wide x 2 high) under the slab along
  the rows of posts, because a 1 mm slab alone is floppy; they put the Qwiic connectors along the arm, cable toward the
  bend. Lens now 15.5 above the floor; pin ends 14 above it before melting. Part 34 x 40 x 9.
- 2026-11-29: OTOS mount v3 (Eric: too much cantilever; move it back from the wheel, at least three screws). Four M4s,
  in all four of the arm's bend-side corner holes (16 and 8 back from its big hole, 16 either side of centre); the
  sensor sits midway between the two rows, 12 back from the big hole, so the board is flanked by screws and nothing
  overhangs. Part 28 x 40 x 9. Not confirmed: that the 8-back pair of holes is free (Eric confirmed the 16-back pair).
  The M4 heads lie 1.3 above the board and 0.5 inside its edge, so the screws go in before the board is riveted and
  stay captive. The motor's screw ends are now 13 clear, so that question is closed.
- 2026-11-29: OTOS mount v4 (Eric): all four holes are free. Screws turned round: heads on top of the plate, nuts on
  the bottom, so the screws come out and the board is riveted on before the mount is fitted. Eric: nuts are 3.3 thick
  (typed "33 mm"), maybe 1 more for a washer. Ours: the nuts sit in hex pockets (7.2 across flats, nut AF 7.0 guessed)
  in a block each side, as tall as the shoulders (3.5), so the block ends at the board's top face; the board covers 0.9
  of each pocket and traps the nuts. A nyloc (5) or a washer under the nut does not fit without 1 more of gap, so a
  washer goes under the head. M4 x 8 ends 1.3 past the nut, 1.3 outside the board's edge. Part 31 x 43 x 9 (the nut
  blocks stand 1.5 past the plate's edges).
- 2026-11-29: OTOS mount, Eric's corrections to v4: the nuts are 3 thick (not 3.3), and the shoulders the board sits on
  are 4 high (at least 3; 4 leaves room for washers). Lens 15.0 above the floor, pin ends 13.5 before melting, part
  28 x 43 x 9.5. The pockets are still hexagons, 4 deep, so a washer does not go in beside the nut; washers under the
  heads, unless Eric wants round open recesses and a wrench instead.
- 2026-11-29: OTOS mount v4 printed (verlet). Eric: the opening between the nut blocks is not enough for the
  surface-mount resistors on the board's connector face: one about 0.5 high, the larger a full 1, just inboard of the
  nut pockets' inner corners (his marked-up screenshot: about +-5 along the arm, 10.7 from the centre line; on one edge
  only, but the board can go on either way). "Go down about 1 mm"; a wall may stay between the pocket corner and the
  cut. v5: the nut blocks stop 1.3 above the board everywhere they are over it (to 0.3 past its edge); outside the
  board they are still full height, so the pockets keep full walls for 2.7 of the 3 nut. Mount-only viewer, floor side
  up: `viewer/otos.html` (`viewer/build_otos.sh`, resistor stand-ins in red). Pictures `scratch/otos_mount/relief_*.png`.
- 2026-11-29: OTOS mount v5, Eric's numbers: the board is exactly 26 x 26 (was a 25.4 guess), and the whole part of
  each nut block that is over the board comes down 1.1 (was our 1.3). Pocket walls full height for 2.9 of the 3 nut.

- 2026-12-05: Phone holder for the Moto G Play (Eric: phone 75 x 150 x 12 in its case, USB out of the bottom, bolt it
  to the verticals; LEGO pin holes in the back matter more than the bolt holes). v1, our picks: one flat part, a pocket
  (76.5 x 155.6 x 13, phone slides in from the open top, 3 mm lips with 45 degree undersides on the sides and bottom) on a
  back plate one LEGO cell (7.6) thick with a 9 x 19 Part Designer pin-hole grid, a 14 wide USB slot in the bottom wall,
  button windows in both side walls 70..125 up (GUESSED). A crossbar to a 32 x 64 pad on each of the two verticals on
  one side (240 apart); six 3.8 holes per pad on the web pattern round channel hole 208 (pads cover channel z 176..240,
  clear of the shelf and top brackets), 6-32 x 1/2 from outside, nuts inside the channel. Shown on the RIGHT side; the
  part is symmetric. Plus-shaped, 272 x 160 x 24.6, so it fits the P1P bed turned 45 degrees (236 x 236). Printed back
  face down (pin-hole cones on the bed), no supports.
- 2026-12-05: Phone holder v2 (Eric: "we do not need those arms"). No arms: the back plate (87.6 x 159.6, 11 x 20 cells)
  lies flat on ONE upright, phone upright. Four pin holes down the middle column (rows 7, 9, 11, 13) become 3.8 holes
  with 7.6 x 4 counterbores on the pocket side for 6-32 socket heads, nuts inside the channel. Plate bottom edge 124.2 up
  the channel puts them on holes 184, 200, 216, 232 (between the shelf and top brackets). Shown on the front-right
  upright's outward web (our pick). Prints flat, back face down.
