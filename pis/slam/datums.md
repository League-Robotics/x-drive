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
| AprilTag 2 | at the yard door, on the east-west zero, just east of the opening | 0 | 0.000 | (2.667, -0.765) |
| AprilTag 3 | on the wall, facing north, on the north-south zero | 9' 2" | 2.794 | (2.667, 2.029) |
| White cross 1 (was dot 1) | on the floor, on the north-south zero; spray-painted cross on an expansion joint since 2026-12-03 | 17' 4" | 5.283 | (2.667, 4.518) |
| White cross 2 (was dot 2) | on the floor, on the north-south zero; spray-painted cross on an expansion joint since 2026-12-03 | 25' 2" | 7.671 | (2.667, 6.906) |
| White cross 3 (was dot 3) | on the floor, on the north-south zero; spray-painted cross on an expansion joint since 2026-12-03 | 32' 3" | 9.830 | (2.667, 9.065) |
| AprilTag 4 | on the brown cabinet at the west end of the patio, on the north-south zero | 37' 5" | 11.405 | (2.667, 10.640) |
| AprilTag 5 | inside, high on the right post of the drawer rack; **12' 8" (3.861 m) south** | 2' 5" | 0.737 | (-1.194, -0.028) |
| AprilTag 6 | inside; 1' 2" north of tag 5, so **11' 6" (3.505 m) south** | 10' 0" | 3.048 | (-0.838, 2.283) |
| AprilTag 7 | inside; **18' 9" (5.715 m) south** ("about"); an east-west tag facing north | 8' 2" | 2.489 | (-3.048, 1.724) |

"Shop frame (expected)" is (shop x, shop y) and uses the two zero lines as the robot measured them (east-west zero at
shop y = -0.765, below; the threshold at shop x = 2.667, the outer face of the north wall):
shop y = west distance - 0.765.

**Correction, 2026-12-03 (Eric): the north-south zero is the OUTER face of the shop's north wall**
(the threshold is flush with it). It had been put at shop x = 2.5, which is the wall's inner face in
the garage drawing as fitted to the lidar; the outer face there is shop x = 2.667, 6.6 in. north.
All shop-frame numbers in this file and in `tools/datums_map.py` (NS0) now use 2.667; tags 5-7 are
2.667 less their taped distance south. The yard fit is tied to the tape, so its residuals do not
change; found positions north of the shop moved with it. Tags 2 to 5 are presumably all 25h9 (2 is, by its photo).

**Floor tag 14 (36h11) was transient and is not a datum** (Eric, 2026-12-03); it has been removed.

**Tags (Eric):** the big tags (2, 3, 4, 5, 6, ...) are AprilTag **25h9**, standing upright on walls
and furniture. Their 'orientation' is the plane they lie in: an **east-west tag** lies in an
east-west plane (it faces north or south; tag 5 faces north), a **north-south tag** in a north-south
plane (faces east or west; tag 6). The small tags on the floor (the robot's own 62) are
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
  (y = -0.6 and +0.5), so the threshold is at about **shop x = 2.5**, good to a few centimetres. (Superseded 2026-12-03: the threshold is the outer face, shop x = 2.667.)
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

The shop map needs no correction: the chalk line agrees to 1 cm and shows no turn; tags 5-7 agree
to about the accuracy of posing a 155 mm tag from 1-3 m. Outside, dot 3 and tag 4 agree with each
other to 6 cm (`pis/tools/dot_tie.py`, robot set on dot 3 facing tag 4).

Ceiling camera: its tags read 23-37 cm off `ceiling_tags.json`; tag sizes now put the camera
0.40 m up against 0.44-0.46 m when it was calibrated, so it has probably been knocked. Not
re-surveyed (the fit did not agree with itself); `ceiling_tags.json` left as it was. Ceiling tags
8, 11 and 14 (25h9) are up and not yet surveyed.

## Robot check of the marks, 2026-12-03

Yard: the floor camera found the three crosses (`golem_web/floor_lines.find_crosses`,
`pis/tools/line_walk.py`, `pis/tools/cross_log.py` -> `pis/scratch/run1203/crosses.jsonl`); the
forward camera posed tags 3, 4, 15, 18. The yard SLAM map was then fitted to the five taped yard
marks (`pis/tools/site_map.py`, similarity: turn 88.6 deg, scale 1.077, i.e. SLAM 7.7 % short).
Map: `pis/slam/site_map.png`.

| Mark | Robot (shop x, y) | Off the tape | Fitted without it |
|---|---|---|---|
| Cross 1 | (2.608, 4.608) | 11 cm | 15 cm |
| Cross 2 | (2.609, 6.779) | 14 cm | 17 cm |
| Cross 3 | (2.629, 8.983) | 9 cm | 13 cm |
| Tag 3 | (2.741, 2.042) | 7 cm | 21 cm |
| Tag 4 | (2.748, 10.746) | 13 cm | 30 cm |
| Tag 15 (not taped) | (1.13, 5.46) | - | - |
| Tag 18 (not taped) | (3.87, 9.42) | - | - |

Inside (shop localiser, forward camera, sightings within 2.5 m, no fit):

| Mark | Robot (shop x, y) | Off the tape |
|---|---|---|
| Tag 2 | (2.562, -0.581), 31 sightings from 0.8 m | 21 cm (18 west, 10 south): the board is at the door's east jamb |
| Tag 5 | (-1.318, -0.016), 7 sightings from 1.6 m | 12 cm south |
| Tag 6 | (-0.846, 2.317), 81 sightings from 0.9 m | 3.5 cm |
| Tag 7 | (-3.232, 1.607), 56 sightings from 1.3 m | 22 cm (18 south, 12 east); taped "about" |

Chalk line (east-west zero), floor camera standing on it (`tools/chalk_fit.py`: the chalk's ridge
row by row, carried onto the floor with the calibration, fitted in the shop frame), at shop x -0.59:
y = -0.7765 facing south, -0.7664 facing north; **mean -0.771, 0.6 cm from the tape** (-0.765), along
shop x within 1.5 deg (mean of -0.2 and +3.2). Further south (x -1.1) the chalk has worn to a stub;
north of x -0.3 the robot could not get onto it (stalled at y -0.3, twice).

Yard, second pass (new SLAM session, `scratch/run1203/crosses2.jsonl`, fitted on its own):
SLAM 12 % short (scale 1.120); crosses at (2.387, 4.265), (2.483, 6.703), (2.453, 9.076), i.e.
35, 13 and 14 cm from the first pass. Tag 3 was seen only from the door (2 m, oblique), so this fit
is weaker (residuals 5 to 31 cm). In both passes SLAM's own map is shortest between crosses 1 and
2 (2.02 and 2.18 m for 2.39 m taped) and nearly right between 2 and 3 (2.05 and 2.12 m for 2.16):
the error is local, so correct it mark by mark.

Ceiling tags (25h9, 2.62 m up; `tools/ceiling_survey.py` over the logs of 12-02 and 12-03 together,
`slam/ceiling_tags.json`; camera height 0.52 m by the fit against 0.38 m by the tags' size, so
treat these as good to about 10 cm). Today's log alone gave the same places within 9 cm except
12 and 13 (22 cm, looser fit). A last tour round tags 8 and 9 (robot short of grip, battery
collapsing) made the joint fit worse (16 cm rms), so it was not used
(`scratch/run1203/ceiling_tags_with_last_tour.json`). The ceiling camera needs re-calibrating on
the robot before these get better than about 10 cm.

| Tag | Shop (x, y) | Sightings | Scatter |
|---|---|---|---|
| 8 (new) | (-1.154, -1.920) | 202 | 15 cm |
| 9 | (-3.051, 0.248) | 34 | 10 cm |
| 10 | (-1.054, 1.452) | 1009 | 9 cm |
| 11 (new) | (2.233, 0.087) | 133 | 5 cm |
| 12 | (0.302, -0.193) | 1017 | 9 cm |
| 13 | (-0.458, -0.475) | 1014 | 8 cm |
| 14 (new) | (2.123, 1.449) | 95 | 1 cm (few stops) |
