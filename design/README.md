# X-Drive robot: physical design

Printed parts for the X-drive FTC robot. Follows the garage
[CAD guidelines](http://robot-garage.home/cad-design-projects/guidelines).

## Layout

| Path | What |
|---|---|
| `photos/` | Photos of the real robot. `python3 photos/server.py` serves a phone upload page on port 8765. Comparison pages: `python3 -m http.server 8772` from `design/`. |
| `vendor/<brand>/*.STEP` | Official vendor CAD, downloaded unchanged. |
| `vendor/<brand>/stl/` | STL conversions for OpenSCAD `import()`. Rebuild: `/Applications/FreeCAD.app/Contents/Resources/bin/freecadcmd tools/step_to_stl.py` |
| `assembly/frame.scad` | Whole frame mock-up: chassis (guessed), verticals, sockets, brackets, crossbars, shelf. |
| `viewer/` | 3D viewer build (garage 3D Viewer Reference): `bash design/viewer/build.sh` writes `viewer/frame.html` at the repo root. Serve the repo root (`python3 -m http.server 8773`) and open http://127.0.0.1:8773/viewer/frame.html |
| `tools/` | Build scripts. |
| `scratch/` | Renders and comparison pages (generated). |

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

## Parts

| Part | File | Status |
|---|---|---|
| Beam socket | `parts/beam_socket/beam_socket.scad` | v1 concept; tab sizes guessed (A–F on `scratch/beam_socket/plan.svg`) |
| Shelf bracket | `parts/shelf_bracket/shelf_bracket.scad` | v1: open_back and plug variants, STLs ready to try |
| Lidar pavilion | `parts/lidar_mount/lidar_mount.scad`, `lidar_legs.scad` | v5: v4 base plate kept; legs + feet printed 2026-11-28, deck printing 2026-11-29. Viewer `viewer/lidar.html` still shows v4 |
| Tag hat | `parts/tag_hat/tag_hat.scad` | v1, STL ready, not printed. Pictures: `scratch/tag_hat/` |

Build all STLs and run the fit checks: `bash tools/make_parts.sh` (STLs go in `parts/*/stl/`).
