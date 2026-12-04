# Running Golem: lessons from the sessions of 2026-11-21 to 2026-12-03

A playbook for an agent driving the X-drive robot ("Golem") around the shop and the yard: how
to get places, how to localise and map, and what to do when stuck. Distilled from all the archived
conversations on 2026-12-03. Details and history: [README.md](README.md),
[slam/datums.md](slam/datums.md), [xdrive_base/README.md](xdrive_base/README.md).

## Before anything

1. **Status:** `curl -s http://golem.home/drive/status.json` (battery_mv, state, note, guard,
   traction) and `curl -s http://golem.home/api/nav` (pose in the shop frame, `loc.score`: 2 to 3
   is a good lidar fit, `loc.known`).
2. **Lights:** grab `http://golem.home/api/frame/color.jpg`; if it is dark, switch the Shelly on
   (`curl -s "http://garage_lights.home/rpc/Switch.Set?id=0&on=true"`), pre-authorised. The PIR
   can turn them off mid-run: `pis/tools/lights_watch.sh MINUTES` re-lights only when a frame is dark.
3. **Battery:** about 11.6 V fresh. The drive refuses under 10.4 V, tools stop at 10.9 V; a pack
   can collapse suddenly (11.3 to 9.0 V at 0.55 m/s). All Pis go dark when it does.
4. **Who does what:** thor = drive node (`xdrive-base`), vidar = lidar, depth camera, SLAM,
   navigator, sensor API; heimdall = web front (Golem 192.168.4.100) plus floor and ceiling
   cameras (unplugged and back on 2026-12-03 evening; re-plugged ceiling camera: check its fit). `./pis/thor.sh 'cmd'` (or `-H 192.168.4.144` for vidar). If ssh over Wi-Fi hangs, go
   through heimdall over the robot's wired net (10.77.0.N).

## Frames and marks

- **Shop frame:** +x true north (the yard door's wall), +y true west, metres; origin under the
  overhead floor camera (buzzkill camera 7). Use compass words with Eric; draw maps **south up, west
  right, with a compass rose**.
- **Site grid (Eric's tape, golden):** origin = AprilTag 2 at the yard door. North-south zero = the
  yard door threshold = the outer face of the north wall (shop x = 2.667, corrected 2026-12-03 from 2.5, the inner face); east-west zero = the chalk line (shop y = -0.765).
  shop y = feet-west-in-m - 0.765. Table of marks: [slam/datums.md](slam/datums.md). Fit robot maps
  to the marks, never the reverse, and check walls are parallel to the zero lines before showing.
- **The garage drawing is the map prior** (`slam/garage_existing.json`, `tools/garage_overlay.py`):
  the existing garage from the CAD project, north wall corrected to L = 266 in. It fits the lidar
  map to 0.05 deg, median 6.6 cm. Eric trusts it more than robot maps.
- Tags: upright wall/furniture and ceiling tags are **25h9, 155 mm**; small floor tags (and the
  robot's own #62) are 36h11. Ceiling tags are 2.62 m up. Tags 15 and 18 outside are not taped.
- Outside, on the north-south zero west of tag 2: white marks at 17' 4", 25' 2", 32' 3"
  (dots until 2026-12-03, now **white crosses**), tag 3 on the wall at 9' 2", tag 4 on the brown
  cabinet at 37' 5". The patio is concrete and covered in white paint specks.

## Getting places

**Inside: the navigator.** `POST /api/nav/goto {"x","y"}` (shop frame), `/api/nav/tour`,
`/api/nav/turn {"deg"}`, `/api/nav/stop`. It localises each lidar scan against the saved shop grid
(about 2 cm) and plans around lidar and depth obstacles. `tools/nav_run.py NAME X Y ...` runs and
charts. If lost: `POST /api/nav/fit {"x","y"}` with a rough hint (accepted within 0.6 m).

**Going outside:**
1. Tie SLAM to the shop near the door: `uv run -q --with numpy pis/tools/slam_anchor.py 1.0 0.0 1.9 0.0`
   (needs a few cm rms; if it is tens of cm, reset SLAM, let the robot stand still, redo). This
   also switches on 'follow SLAM outside' (only north of the shop's north wall). **Lost at every
   sensor-API restart: redo before each trip.**
2. Navigator goto through the door and along the patio, e.g. (3.1, 0) -> (3.2, 3) -> (3.2, 6) ->
   (3.1, 8.6) at 0.3 m/s (2026-12-03, daylight, no stalls).
3. **SLAM is short outside**: about 10 % along the patio, and once bent 30 deg halfway. Correct it
   piecewise with the marks (tags, crosses), never with one rigid fit of the whole map.

**Coming back in:** the planner refuses the door (gap under its 0.54 m clearance) and the guard
blocks near the tarp. What worked on 2026-12-03: guard off, strafe west off the tag 2 box, one
burst straight in (0.3 m/s for 4 s), guard line back, then `/api/nav/fit {"x":1.3,"y":0}` inside.
Outside, bursts of 0.15 to 0.2 m at 0.25 m/s stall on the joints; 0.45 m/s for 0.45 s goes.
**Restarting xdrive-base resets odometry**, and the navigator's pose can jump (once to a false lidar
match 1.3 m away). Switch the guard off from just outside the door, where the pose no longer
matters, steer the last metre by the forward camera, and after the guard line is back run
`/api/nav/fit` with a hint inside (score 2+ means it took). Trust the map pose; confirm with one 360 deg sweep for tags 2 and 3; then
drive straight at the doorway with velocity bursts, guard off if needed. Never steer by eye. The
pegboard door leaf is the west side of the gap, the tag 2 box the east side.

**Never** go out the 32 in. door on the west side (step outside).

## When stuck

- **Velocity bursts, not goto, when loaded or on rough concrete.** A goto's slow final crawl does
  not turn the wheels; the node calls it stuck and twists 30 deg, again and again.
  `xdq vel -- vx vy w secs` at about 0.3 m/s and 0.9 rad/s; `tools/explore_map.vmove`.
- **Shake loose:** `X=/opt/xdrive_base/xdq; $X vel -- -0.4 0 0 0.6; $X vel -- 0 0 1.5 0.5;
  $X vel -- 0 0 -1.5 0.5;` and sideways bursts. Freed it inside and out. Zero wheel counts do not
  mean the motors are dead; restarting the node does not help.
- **Guard blocking** (note 'blocked', guard 0.0): check `/drive/status.json`. Turning is always
  allowed. To turn the guard off: `XDRIVE_BASE_ARGS="--guard off"` in `/etc/default/xdrive-base`
  on thor and restart `xdrive-base`; **put the full line back afterwards**
  (`--v-max 0.6 --guard-stop 0.42 --guard-slow 0.70`).
- **No grip** on warped floor: one diagonal pair is light. Face the direction of travel (all four
  wheels push), turn 20 deg either way, or a quarter turn. Known bad patches: about (-1.9, -1.8)
  and the north-east corner of the west bench.
- Low things the lidar (40 cm up) and depth camera miss: cabinet legs, a patio heater base, a trash
  can, the tarp and boards north-east of the yard door. Keep the planner's clearance; zero
  clearance drove it into the trash can.
- Small precise moves (under about 10 cm) trip the stuck detector: measure from beside a target
  rather than nudging onto it.
- Stopping: `xdq cmd stop`, or `sudo systemctl stop xdrive-base` once and check it. Killing a
  script on the Mac does not stop a move already sent. Stop the node before Eric handles it.

## Mapping and surveying

- **Survey while still**: `tools/survey_log.py OUT.jsonl` runs beside any driver and logs wall tags
  (forward camera, posed from size), floor tags, lines and dots (floor camera), ceiling rays, with
  both the SLAM and the shop pose. A tag posed from more than about 3 m is only good to tens of cm:
  get within 1 to 3 m. Start a new log after a SLAM reset.
- Inside, the shop localiser is already right to the marks (chalk line 1 cm, tags 5 to 7 within
  6 to 13 cm). No correction to the shop map is needed.
- **Floor camera:** centre of picture 0.25 m ahead of the centre of rotation, 0.24 mm/px, sees
  14 to 40 cm ahead. At night the robot's shadow covers what is under it; paint specks pass the dot
  finder. **The floor reader looks for crosses now, not dots** (`floor_lines.find_crosses`,
  `tags.json` key `crosses`, cyan bars on `/tags/frame.jpg`; Mac side `tools/cross_find.py`). Its
  frames lag a move by about one frame: wait for the `frame` count in `tags.json` to go up by 2.
  Even so, a frame can be older than it looks: before trusting 'no cross here' after a move, take
  two fresh frames. 0.25 m steps can step over a crossing (the view is only 26 cm deep): use
  0.12 m near a mark. A stain once read as a cross indoors; since 2026-12-03 the two bars must
  hold 70 % of the paint (`in_bars`; real crosses 0.80 to 0.98).
- **Faint chalk** is missed by the floor reader's line finder; `tools/chalk_fit.py` measures it
  from a standing robot (mm-level fit; do both directions and take the mean).
- **The yard crosses** are big spray-painted crosses on the expansion joints, long arm east-west,
  within about 10 cm of Eric's tape (site fit); in navigator terms outside they sat at shop x about
  2.3, so a walk along x = 2.6 misses them under the floor camera.
  Walk the line with `tools/line_walk.py OUT --x 2.35 --y1 9.5 --heading 90 --stop-on-cross`,
  then log each with `tools/cross_log.py OUT.jsonl LABEL` (cross position in shop, map and odom
  frames, plus forward-camera tags).
- **Yard map:** `tools/site_map.py` fits the yard SLAM map to the marks (tags 3, 4, crosses 1 to
  3) with a similarity plus a smooth local correction, and draws the shop (lidar + garage drawing)
  and the yard on one south-up canvas with every mark. On 2026-12-03 SLAM ran 7.7 % short outside
  (scale 1.077), residuals 7 to 14 cm.
- **Navigator outside:** it follows SLAM through the anchor north of the shop's north wall. It no
  longer requires a lidar fit score under 0.45 there (2026-12-03, sensor_api), which had let its
  pose drift 0.45 m. A `/api/nav/fit` hint outside makes it 'find itself' and lose the pose; to
  put it back, `POST /api/nav/fit {"x","y","rot"}` sets the pose directly.
- **Ceiling camera:** probably knocked on 2026-12-02 (tag sizes say 0.40 m up, it was calibrated at
  0.44 to 0.46). `tools/ceiling_log.py` + `tools/ceiling_survey.py` (it overwrites
  `slam/ceiling_tags.json`: copy it first). Fit one day's log alone and it can go wrong (2026-12-03:
  camera 0.25 m by fit vs 0.74 m by size); fit it with the older logs. Tags 8, 11, 14 first seen
  2026-12-03; tags 11 and 14 are over the north end, by the yard door.
- **Lights:** the garage lights went off by themselves mid-run on 2026-12-03 with the big south
  door open: the forward camera coped on daylight, the ceiling camera saw nothing for 45 minutes.
  Check `/ceiling/tags.json` sees tags, not just that the logger runs; keep `lights_watch.sh` going.
- **Waiting on the navigator:** right after a goto or turn, `/api/nav` can still say `idle` for a
  moment. Count `idle` as done only after it has been seen moving (or a few seconds), and check the
  pose is near the goal: a script that did not shot three faces from the wrong place (2026-12-03).
- Saved maps: `tools/map_grab.py` (slam_toolbox's own savers fail on vidar); explore_map saves every
  few steps. A false lift resets SLAM, so save often.

## How Eric wants it done

- Keep driving until the battery is done; fix stalls yourself; ask only for physical help.
- Links he can click (PNG or http page), never file paths, SVG or PLY. Test charts in
  `pis/scratch/`, commanded vs measured.
- Check the page or picture yourself before saying it works.
- Measure first, one change at a time, charts of every run (two brown-outs came from untested
  gains). Never step all four wheels hard.
- His tape measurements and the garage drawing outrank robot maps.
- Don't stop to ask whether a door is open or what a mark looks like: go and look.
- Commit only when asked.
