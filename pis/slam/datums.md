# Datums: measured reference marks in the shop and yard

Eric sets out marks on the floor and walls so positions can be checked by tape measure. This file
records what each mark means and where it is in the robot's shop frame (`pis/golem_web/gridmap.py`:
shop +x is true north, +y is true west, metres).

## The site grid and the marks (Eric, 2026-12-02)

Origin **(0, 0) is the centre of AprilTag 2**, where the two zero lines cross: the east-west zero
(the chalk line) meets the north-south zero (the yard door threshold, carried on west along the
outside of the shop's north wall). Distances along the north-south zero are measured **west** from
the origin. Tape measure, feet and inches as Eric gave them.

| Mark | Where | West of the origin | m | Shop frame (expected) |
|---|---|---|---|---|
| AprilTag 2 | at the yard door, on the east-west zero, just east of the opening | 0 | 0.000 | (2.5, -0.765) |
| AprilTag 3 | on the wall, facing north, on the north-south zero | 9' 2" | 2.794 | (2.5, 2.029) |
| White dot 1 | on the floor, on the north-south zero | 17' 4" | 5.283 | (2.5, 4.518) |
| White dot 2 | on the floor, on the north-south zero | 25' 2" | 7.671 | (2.5, 6.906) |
| White dot 3 | on the floor, on the north-south zero | 32' 3" | 9.830 | (2.5, 9.065) |
| AprilTag 4 | on the brown cabinet at the west end of the patio, on the north-south zero | 37' 5" | 11.405 | (2.5, 10.640) |
| AprilTag 5 | inside, high on the right post of the drawer rack; **12' 8" (3.861 m) south** | 2' 5" | 0.737 | (-1.361, -0.028) |
| AprilTag 6 | inside; 1' 2" north of tag 5, so **11' 6" (3.505 m) south** | 10' 0" | 3.048 | (-1.005, 2.283) |
| AprilTag 14 (36h11, on the floor) | by the robot: centred in the floor camera, which Eric measured as 25 cm ahead of the robot's centre of rotation on its centreline; robot at shop (-0.449, -0.177) facing 179 deg | 0.59 m (1' 11.3") | 0.592 | (-0.699, -0.173); 3.20 m south |
| AprilTag 7 | inside; **18' 9" (5.715 m) south** ("about"); an east-west tag facing north | 8' 2" | 2.489 | (-3.215, 1.724) |

"Shop frame (expected)" is (shop x, shop y) and uses the two zero lines as the robot measured them (east-west zero at
shop y = -0.765, below; the threshold at about shop x = 2.5, not yet measured to the seam):
shop y = west distance - 0.765. Tags 2 to 5 are presumably all 25h9 (2 is, by its photo).

**Tags (Eric):** the big tags (2, 3, 4, 5, 6, ...) are AprilTag **25h9**, standing upright on walls
and furniture. Their 'orientation' is the plane they lie in: an **east-west tag** lies in an
east-west plane (it faces north or south; tag 5 faces north), a **north-south tag** in a north-south
plane (faces east or west; tag 6). The small tags on the floor (14, the robot's own 62) are
**36h11**. Heights of the upright tags not given yet.

Check: from shop (-0.426, -0.630) facing 166 degrees, the forward camera saw tag 5 (25h9) at
column 461 of 640, about 15 degrees right of straight ahead; the table's position for tag 5 puts it
19 degrees right. The camera's field of view is not calibrated, so that is agreement to within it.

First check against the yard trip of 2026-12-02 (`pis/README.md`): at the west end the robot was
about 1.3 m short of the brown cabinet, which SLAM put at shop y = 9.70 and raw odometry at 8.03.
The cabinet's tag is at 10.64 by tape: SLAM's 9.70 + 1.3 = 11.0 is about right; odometry's is
2 m short. So the OTOS does under-read outside.

## North-south zero: the yard door threshold

- **What:** the threshold of the yard door (the door in the north wall that leads out to the
  patio), the seam where the shop's concrete meets the outside slab. This line is **0 for
  north-south**: positions north and south are measured from it, north positive (Eric, 2026-12-02).
- **Marked by:** AprilTag **25h9 #2**, printed with the label "ID 2", on a board leaning against
  the siding at the door jamb, its foot on the threshold seam. Photo from Eric, 2026-12-02.
- **Readable by the robot:** not yet. AprilCam detects only AprilTag 36h11 and ArUco 4x4, so
  it does not see 25h9 (its detector found nothing in Eric's photo; plain OpenCV's 25h9
  dictionary found ID 2 on it). Reprinting as 36h11 is one fix
  (`pis/scratch/datum_tags_36h11_1-4.pdf`); adding 25h9 to AprilCam is the other.
- **In the shop frame:** the door's two jamb faces are at shop x = 2.45 to 2.53 by the lidar
  (y = -0.6 and +0.5), so the threshold is at about **shop x = 2.5**, good to a few centimetres.
  Not yet tied to the seam by a measurement.

## East-west zero: the chalk line by the blue cabinet

- **What:** a white chalk line on the floor running north-south, from the foot of the steel drawer
  rack (Flats, Block, Brass, ...) to the blue Ryobi cabinet, south of stop 1. This line is **0 for
  east-west** (Eric, 2026-12-02, with a photo). Which way is positive is not said yet.
- **In the shop frame:** **shop y = -0.765 m** (true east of the shop frame's origin by 0.765 m),
  measured 2026-12-02 by the robot with its downward camera (`pis/tools/line_measure.py`):
  - facing south: the line through shop (-0.414, **-0.762**);
  - facing north: through (-0.456, **-0.767**).
  Each from two spots 10 cm apart sideways (that gives the picture's scale, 0.50 to 0.52 mm per
  pixel at the bottom of the picture) and the lidar localiser's pose (fit 2.1 to 2.7). The two
  directions agree to 5 mm, so where the robot's centreline falls in the picture is right to about
  2.5 mm; what is left is the localiser's own error, about 1 to 2 cm.
- The line runs along shop x to within a few degrees (its slope in the picture was 0.7 and 4.5
  degrees, not corrected for the camera's perspective).

## Robot check of the marks, 2026-12-02 night

The shop's lidar map (the localiser's shop frame) against the tape, from a looped tour with a full
turn at each stop (`pis/tools/survey_log.py` -> `pis/scratch/explore/survey_shop.jsonl`,
`pis/tools/shop_check.py`). Golden map of the tape: `pis/slam/datums_map.png` (`pis/tools/datums_map.py`).

| Mark | Robot (shop x, y) | Off the tape | How |
|---|---|---|---|
| Chalk line (east-west zero) | y = -0.755, along x within 0.4 deg | 1.0 cm | floor camera, `chalk_measure.py` |
| Tag 5 | (-1.294, -0.074) | 8 cm | forward camera, 0.9 m |
| Tag 6 | (-0.90, 2.33) | 11 cm | forward camera, 0.8 m |
| Tag 7 | (-3.28, 1.65), 0.70 m up | 6-10 cm | forward camera, 2.3 m |
| Tag 2 | (2.60, -0.557) | 21 cm west | forward camera, 0.8 m: at the yard door's east jamb (y -0.56), not 0.2 m east of it. Board moved, or not on the chalk line's extension: to check |
| Floor tag 14 | - | not there | floor camera within 4 cm of its spot saw bare concrete |

The shop map needs no correction: the chalk line agrees to 1 cm and shows no turn; tags 5-7 agree
to about the accuracy of posing a 155 mm tag from 1-3 m. Outside, dot 3 and tag 4 agree with each
other to 6 cm (`pis/tools/dot_tie.py`, robot set on dot 3 facing tag 4).

Ceiling camera: its tags read 23-37 cm off `ceiling_tags.json`; tag sizes now put the camera
0.40 m up against 0.44-0.46 m when it was calibrated, so it has probably been knocked. Not
re-surveyed (the fit did not agree with itself); `ceiling_tags.json` left as it was. Ceiling tags
8, 11 and 14 (25h9) are up and not yet surveyed.
