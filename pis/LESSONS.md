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

**Never** go out the 32 in. door in the **south** wall, directly opposite the yard door (step outside). There is no west door (Eric, 2026-12-05); older notes that say 'west door' or 'west wall' for it used the floor camera's wrong axis names.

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

## Wet patio and outside poses (2026-12-04)

- **Drips, not puddles** (Eric, later the same day): puddles are fine to drive through; keep the
  robot out from under water dripping off roofs and awnings. Once the drips stop, ignore the wet.
- Older note, superseded by the line above: **Eric: go around wet spots** (drips after rain). Find them in the forward camera (darker
  patches, sky reflections) and place them with `scratch/yard_20261204/floorpix.py X Y TH u v ...`
  (pixel -> shop floor from the pose and forwardcam_info.json; good to about 5 cm at 1 m, poor past
  2 m: confirm from close). The floor camera (`/tags/frame.jpg`) shows wet concrete under the nose.
  Seen 2026-12-04: by the yard door (x 2.79-3.05, y 0.25-0.70), a puddle on the joint line
  (x 2.92-3.41, y 2.76-3.14) and a wet stretch around y 6.3-7.5 (puddle x 3.1-3.5, y 7.2-7.5).
- **Past the joint-line puddle:** only about 0.45 m dry between it and the cabinet row. Face north
  with the nose against the green cabinet and strafe at 0.45-0.55 m/s for 0.5 s; at about y 3.3
  the cabinet's white base sticks out and catches the front-right wheel: back off 5 cm, then strafe on.
- **Don't restart xdrive-base outside.** It resets odometry, and SLAM jumps (0.4 m at the restart,
  and back again once it re-matches), which the 'follow SLAM' pose copies. Fix: measure the
  wall's foot (x 2.667) with floorpix and tag 3 (`scratch/yard_20261204/tagcheck.py`), fit,
  and re-tie the anchor so the current SLAM pose maps to it
  (`scratch/yard_20261204/reanchor.py X Y TH`). Tag 3 within 4 cm after that.
- SLAM still drifts about 0.4 m along the patio and back; at the door the jambs in the lidar
  showed it. Read the pose off the jambs before the last burst in.
- **Going out, the west jamb snags the left side** (2026-12-04). A goto from the shop to the
  patio turned west while still in the doorway (x 2.82): the drive said `stuck`, velocity
  commands made 40 mm of error and no motion, and a push forward only pivoted it 15 degrees
  left. Lidar showed the jamb 0.30 m off the left side (radius 0.24). Fix: strafe right (north
  and east, the open side) 0.4 m/s for 0.8 s, re-fit, then goto again. Go straight out to
  x 3.2 before turning west.
- **Drive state `stuck` stays until the next goal.** base_node sets it when a goal gives up
  ("driven 2.5 s without moving"); stopping the navigator leaves it showing. The base still
  takes velocity bursts and new gotos: test with a short burst before treating it as stuck.
- **Coming back in** (2026-12-04): goto (3.25, 0.5), turn south, centre in the gap the lidar
  sees (something stands in the west half of the doorway, about y 0.55-1.15 at x 2.70), burst
  0.3 m/s forward, fit off tag 5 (on the shelf, shop -1.318, -0.016), then goto inside.
- **Outside cabinets in the 3D model:** `cabinet_photos.py plan OUT --yard --panel 1.0 --clear 0.40`
  plans standpoints on the patio for Eric's yard boxes; `shoot`, `texture` as inside;
  `scratch/yard_20261204/shoot_here.py OUT FACE...` shoots planned faces from where the robot
  stands (to keep off wet floor); `shop3d_export.py --tex DIR DIR` takes several texture sets.
- **Photos must be square-on, not placed by pose** (Eric 2026-12-04: pose-placed photos were
  "terrible", half black, the tag 4 cabinet missed). `pis/tools/yard_faces.py`:
  `loc` (fit the raw scan to the model's outlines; y from tags 3/4, crosswise faces or the brown
  cabinet's range, never from the long faces, which let it slide along the patio), `face OUT FID
  [--dist --shift]` (go, square up on the fit heading with slow 0.2 rad/s velocity turns and
  strafes, refuse to shoot unsquared), `cut` (texture from the measured face ends, edge-snapped,
  border replicated: no black), `faces` (texture set for shop3d_export).
- **SLAM outside runs short along the patio**: up to 1.25 m at y 8.8. Fix y from tag 4 or the
  brown cabinet's range straight west (its east face: tape 10.64 at the tag, Eric's box 10.43).
- **Two frames:** north of x 2.55 the navigator follows SLAM through the anchor; south of it, its
  own fit. A correction must go to both (`/api/grid/anchor` and `/api/nav/fit {x,y,rot}`).
- The navigator can't plan into the bench area south of the patio line (x < 2.7, y 5-7) or into
  the gate recess; if the robot ends up there, get it out with `xdq vel` bursts. After the bursts
  its pose was frozen and `/api/nav/fit` with rot did nothing; it came back after a small
  velocity turn (odometry moving again). ICP from a stale navigator pose fits a wrong place:
  start from dead reckoning (odometry deltas) instead.
- **Pose dropped on the patio (fixed 2026-12-04, sensor_api.py):** one tick without odometry stored
  (0, 0) as the last place, so the next tick looked like a >0.4 m jump ("drive node restarted") and
  the navigator dropped its pose. Out on the patio odometry is ~6 m from its origin, so any TF miss
  did it. The sensor API runs on **vidar** (`play.sh playbooks/golem_web.yml --limit vidar`).
- After a sensor-API restart it has no odometry until the base moves: `/api/nav/fit {x,y,rot}` is
  taken but no pose shows until a small `xdq vel` turn. Then `/api/nav/fit {"hold":true}` and re-tie
  the anchor (`scratch/yard_20261204/setpose` style: `reanchor` + fit).
- In front of the green b03 row the lidar (0.31 m) looks under the cabinets and the fit slides along
  the row; `square_up` now strafes at most 0.15 m a step and 0.45 m in all.
- **Don't count lidar outside with a drifting pose.** Re-anchoring with `count_from_x 2.65` painted
  walls across the patio's grid and the navigator could not plan ("could not get to", clearance
  under 0.24 m). `yard_faces` now anchors with `count_from_x 99` (count nothing); the patio's
  counts were cleared with `POST /api/grid/clear?what=outside` (x >= 2.70; the old grid is kept as
  grid_before_clear_*.npz in the grid dir on vidar). The nav map: `/api/nav/base.png`.
- **SLAM following outside ('hold') jumped 1 m** and put the robot inside the b03 cabinets: turned
  off (`/api/nav/fit {"hold":false}`); odometry plus `yard_faces loc` fixes did better.
- Check every shot by eye before it goes in: a reshoot overwrites `sq/FID.*`, and a bad pose
  overwrote the good brown-cabinet shot with the yellow tarp next to it.
- Box 19 (x 0.81-1.52) hides the south end of the brown cabinet's face; shoot it whole from
  (3.03, 8.13): `face OUT b04_3_p --dist 2.1 --shift -0.12`.
  Better: `scratch/yard_20261204/brown_servo.py OUT` squares up by the lidar line ahead and tag 4's
  sideways offset alone, no map pose (2026-12-04 afternoon: 0.6 deg, 1.95 m, first try).
- **The patio pose can be badly wrong with nothing to show it** (2026-12-04 afternoon): after a
  5 m goto the navigator was 1 m off along the patio and once 180 deg off in heading, and its pose
  sometimes stopped following odometry (robot moved, pose did not; later `None`). Suspect
  `odom_at` handing back the stale `last_ob` while transform lookups fail (vidar load ~7), then the
  0.4 m 'jump' check dropping the pose. Before each face, fix the pose from tags:
  `scratch/yard_20261204/tagpose.py [h HEADING] [--set]` (two of tags 2/3/4 in view: a rigid fit,
  4.6 cm residual; one tag needs the heading). Check the photo against what should be there.
- **The lidar sees nothing straight ahead under the b03 cabinets**: `square_up`'s camera range reads
  `none`, the distance step never fires, and the shot comes from wherever the ICP thinks. Back off
  with `xdq vel -- -0.45 0 0 0.55` (slower bursts stall) and use `--nogo`.
- Near the wall (b07, y 2.9-3.5) the guard keeps it from backing past 0.6 m from the face: shoot
  there with `--dist 0.6 --nogo`.
- **Eric's box b02 (y 3.54-5.23) is the green panel (b02_0_0) plus a trash can under a small table
  (b02_0_1)**, not one cabinet.
- After the battery swap vidar was slow to come up (several minutes, no network at all), then fine.
- **Odometry under-reads strafes on the patio badly**: 7 strafe bursts moved 1.4 m and odometry
  said 0.5 m; forward bursts were off too. After any burst run, re-fit: a local ICP sweep
  (x +-0.3, y +-0.4, heading +-20 deg around the guess, best of `Y.icp`) gave 4 cm rms fits in the
  yard; check the answer against the photo (what should be left and right).
- **The navigator runs seconds behind on vidar** (load ~6: the camera driver ~180 %, the sensor API
  ~115 % of 4 cores): a pose set by `/api/nav/fit` showed up 5-8 s later, and a second set sent
  from a stale reading put it back where it had been. Wait ~8 s after moves and sets before reading.
  Frames from `/api/frame/color.jpg` can be stale by a second or more after a turn.
- The 0.4 m 'odometry jumped' check in `sensor_api.py` dropped the pose whenever nav ticks were
  slow; now it needs the odometry back near (0, 0) (a real restart) or a step faster than 0.8 m/s.
- **The yard boxes south of the patio** (cyan 15, 19, 20, 24: Eric's boxes 1, 5, 6, 10) are shot
  from the patio's south edge looking south: `scratch/yard_20261204/plan_more.py` plans them (and
  box 22's passage face) and merges their ids into `cab/plan.json`. Their side faces are in lanes
  ~0.95 m wide (camera ~0.3 m off): not square-shootable. Box 22's south face is in a 0.8 m passage
  east of the yard door: same. Box 19 (crate bench) is not straight: `--ang-tol 3`.
- When a face's outline sits off the real face (pose off sideways, or Eric's box offset),
  `scratch/yard_20261204/recut.py OUT FID DX DY` re-cuts with the saved pose shifted.

## Back in through the yard door (2026-12-05)

- **The doorway looks shut from the west side.** From the patio west of the door (y over 0.5) the
  camera sees only the pegboard leaf, coplanar with the wall, hinge and caster: it is the fixed
  west side of the gap, not a closed door. Look from in front of the gap (y about 0), where the
  lit shop shows between the tag 2 box and the leaf, before saying the door is shut.
- What worked: goto (3.35, -0.12), face 180, then check alignment in the robot's own frame from
  `/api/state` `scan` (base_link): jambs at +0.47 / -0.54 m, 0.6 to 1.0 m ahead, nothing in the
  path. One `xdq vel -- 0.3 0 0 4` went straight in, no guard stop. `/api/nav/fit {"x":2.0,"y":-0.05}`
  gave score 1.4 in the doorway; a goto to (1.3, -0.05) brought it to 2.4.
- The voice agent will not do this (its INSIDE limits; 'not by voice'), and the planner says 'no
  clear way' through the door: it needs an agent with the burst.
- On the way to tag 7 the planner went along the south aisle (x about -2.2) hugging the drawer
  cabinet's south face (0.20 m to it) and gave up with 'no grip' at (-2.2, -1.6). Strafing 5 cm
  off it and a goto to (-2.35, 1.65) went through. Tag 7 is seen from there facing 180; the desk
  chair stands in front of it.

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

## Localizing on the patio (2026-12-05 evening)

- **Why it was lost outside:** the count grid's patio counts were cleared on 2026-12-04 (smeared walls),
  so the lidar had nothing to fit out there (score 0.09) and it ran on odometry, which under-reads on
  the concrete: 1.6 m off along the patio after one trip.
- **The map is fine; the patio is a corridor.** At a tag-verified pose 78 % of the scan sits within
  10 cm of Eric's yard model (median 4 cm), but ICP started 0.5 or 1 m along the patio fits as well:
  the outlines pin x and heading, not y.
- **Now:** the navigator's localizer fits the scan outside the garage to the model's outlines plus the
  north wall's outer face (navigator.outside_field; localisation only, the planner's map is unchanged;
  y nudges there damped to 0.2). The sensor API reads the wall tags 2/3/4 from the forward camera
  about once a second on the patio (x > 2.3) and takes y from them (x at 0.2-0.5); a fix over 0.3 m
  needs two sightings that agree, over 2 m is refused. `/api/nav` shows the last one as `tag_fix`.
  The voice agent looks at the nearest tag on arrival outside if there was no fix in the last 30 s,
  and after the door routine waits for a good fit (asks for a find near the dead-reckoned spot).
- Test: in → tag 3: arrived with tag 3 1.01 m straight ahead, 8 cm off to one side; nav and tag agreed to 5 cm.
- **A bug that cost a run:** the outside mask's slice started at a negative index (the garage's south
  wall is past the grid's edge), the slice was empty, the model replaced the whole field, and indoors the
  robot was lost: turned in place 3 minutes, and the door burst stalled (whole-grid finds starved the
  navigator tick, so `/api/nav/vel` lapsed). Test with shop_model.json beside navigator.py.
- **Still open:** coming back, the line-up at (3.35, -0.12) loses grip ~0.15-0.35 m short, every try.
  By hand: turn to 180 there, centre on the jambs, `xdq vel -- 0.3 0 0 4`, then 2.5 s more off the sill.

## Corners, the workbench and stalls (2026-12-05 evening)

- **The chassis is a 0.48 m square: its corners reach 0.34 m.** The planner kept 0.27 m (a circle) and
  caught corners; it now plans at 0.34 m (R_WIDE) and falls back to 0.27 only where there is no wider way
  (the last 0.6 m into a goal may be tight, so standoffs do not move).
- **Eric's model boxes are solid in the planner** (shop_model.json footprints in the static map): the lidar
  at 0.31 m sees the wooden workbench's legs, and the robot hit its corner at (-1.19, 1.28) going tag 7 -> 5.
- That spot (-1.1, 1.4) is also a floor warp (survey rough 80-130; good headings 0/90/180/270). At -45
  degrees it could not push. **No-grip recovery with face_forward never turned** (the bias only applied
  without face_forward): it now turns the body on the spot (to the survey's good heading on a warp, else
  20, -20, 35, -35) and drives on. Eric's rule: when it can't translate, rotate.
- The voice agent files notes to the coding agent at `/voice/dev` (errors by themselves, plus
  tell_developer); answer with `POST /voice/dev {reply_to, text}`. Its first notes found these bugs.
