# xdrive_base: the X-drive's drive node

Runs on thor as `xdrive-base.service` (Ansible role
`pis/ansible/roles/xdrive_base`, `./pis/play.sh playbooks/xdrive_base.yml
--limit thor`). It owns the REV hub, so the fleet's `revhub.service` is off on
thor (`xdrive_run_revhub: false`). `motion-control.service` is unchanged and
still turns the gamepad into `/cmd_vel`.

What it does every tick (25 Hz): reads the wheel encoders, the OTOS and (every
third tick) the hub's IMU; works out where the robot is; moves a reference
pose according to the command; sends the wheels the reference's velocity plus
a pull of the measured pose toward the reference.

| File | What |
|---|---|
| `base_node.py` | The node: hub session, control loop, ROS topics |
| `control.py` | Pose estimate, controller, IMU cross-check, lidar guard. No ROS or hub, so it runs in tests |
| `otos.py` | OTOS through the hub's I2C port |
| `xd.py`, `xd` | Command line on the robot: `/opt/xdrive_base/xd status`, `goto`, `vel`, `cmd`, `scan` |
| `test/test_control.py` | `uv run --with pytest pytest pis/xdrive_base/test` |

## Commands

- **Gamepad / `/cmd_vel`**: a body velocity, not wheel speeds. Full stick is
  0.4 m/s and 1.5 rad/s (`xdrive_base_cmd_linear`, `xdrive_base_cmd_angular`).
  `motion-control` publishes y to the right and z clockwise, so the role
  passes `--cmd-flip-y --cmd-flip-yaw`. Checked 2026-11-30 by publishing fake
  stick messages: forward goes forward, rotate-left turns counter-clockwise,
  strafe-left goes left.
- **`/cmd_vel_direct`**: the same in m/s and rad/s, x forward, y left, z
  counter-clockwise, unscaled. For tools and navigation.
- **Go to a pose at a speed**: `/xdrive/goto`, a JSON string
  `{"x":0.5,"y":0,"yaw":1.57,"v":0.2,"w":1.0,"frame":"odom"}`; `frame: "base"`
  is relative to where the robot is, and its yaw may be several turns.
  `/goal_pose` (PoseStamped, odom) works too. From a shell on thor:

  ```bash
  /opt/xdrive_base/xd goto 0.5 0 90 --v 0.2          # odom frame, yaw in degrees, waits
  /opt/xdrive_base/xd goto 0.3 0 0 --base --v 0.1    # 30 cm forward from here
  /opt/xdrive_base/xd vel 0.1 0 0 2                  # body velocity for 2 s
  /opt/xdrive_base/xd cmd zero                       # recalibrate the OTOS gyro, new odom origin
  /opt/xdrive_base/xd status
  ```

- Limits: 0.4 m/s, 1.5 rad/s, 0.5 m/s^2, 2.5 rad/s^2. Any stick movement
  cancels a goal. With no command the robot holds its place and heading
  (`--no-hold` to coast). Picked up (hub IMU tilt over 20 degrees) or battery
  under 10.4 V: wheels off.

## Out

`/odom` and TF `odom -> base_link` (base_link = centre of rotation, x
forward, y left), `/imu` (hub BNO055), `/wheel_states`, `/xdrive/status` (JSON,
2 Hz: pose, state, tracking error, battery, IMU check, guard). `--log FILE`
writes every tick as CSV (the role logs to `/var/tmp/xdrive_base.csv`);
`pis/tools/track_stats.py` reads it.

## Calibration (2026-11-29 and 30, garage floor)

All of it is the node's defaults (`control.py` `Config`, `base_node.py`
arguments). The OTOS loses its scalars at power-off; the node writes them at
every start, then calibrates the OTOS gyro (robot must be still) and zeroes
the pose.

| What | Value | From |
|---|---|---|
| OTOS angular scalar | -7 (0.993) | lidar over 5 turns; overhead camera agrees to 0.1 % |
| OTOS linear scalar | +30 (1.030) | camera and lidar; see below, good to about 2 % |
| OTOS in base_link | x 0.137 m, y 0.162 m, x axis at +44 degrees | spin fits and camera |
| Hub IMU scale | true = hub / 0.992 | lidar |
| Wheel speed per body velocity | 1315 counts/s per m/s forward, 1385 sideways, 473 per rad/s | drive tests |
| Hub wheel PID | 20, 6, 0 (hub's own is 10, 3, 0) | step tests |
| Reference delay | 0.16 s | tracking tests |
| Robot's AprilTag (36h11 #62) | within 1 cm of base_link, its x axis at -90 degrees | camera |

**OTOS distance scale is not one number on this floor.** Against the camera
the same sensor read 1.3 % short on one patch, 5.9 % short on another, and
the lidar put one 45 cm leg at 3.5 % and the return at 0.9 %. Turning in
place, the OTOS loses 0.6 to 2 mm per radian in a direction fixed on the
floor (not on the robot, not on the OTOS's zero), which reverses when the
turn reverses and differs between two spots 0.5 m apart. Switching the OTOS's
accelerometer fusion off (`--otos-signal 0x0d`) made no difference. Best
guess, not proven: the OTOS's scale depends on its height over the floor, and
the floor is uneven. A tape measure over a long straight would settle the
average; the variation will stay.

## What it achieves

- Go-to moves end within 1 cm and 1 degree by the OTOS (that is the
  tolerance), settled 0.5 to 0.8 s after the reference stops.
- Against the overhead camera, at the stationary points of two runs with
  turns: 3.5 mm rms (5 mm worst) over a 40 x 30 cm square, 9 mm rms (12 mm
  worst) over an 80 x 30 cm run at mixed speeds. Heading: 0.1 % and 0.2
  degrees scatter.
- While moving at 0.2 m/s the robot trails the reference by about 4 cm
  (the 0.16 s it is allowed, plus wheel start-up) and wanders under 1 cm
  sideways; peak speed overshoots 0.20 to about 0.26 m/s on short moves.
- Turning in place for 3 turns each way: the centre comes back to 3 mm, but
  is up to 40 mm off on the way (the OTOS turning error above).
- An eleven-stop tour over 80 x 55 cm with a full turn, on a different
  patch of floor: 21 mm rms, 38 mm worst against the camera. So: millimetres
  locally, a few centimetres over a metre of travel with turns. SLAM (or the
  camera) has to take it from there.

## Stuck

If the wheels are driven for 2.5 s and the robot has not moved 12 mm or
turned 2 degrees, the node stops, drops the goal, ignores commands for 2 s
and reports `state: stuck`. Added after the tour above: on one leg two
diagonal wheels spun at full commanded speed for 35 s with the pose fixed to
the millimetre, until the tool's timeout. The overhead camera shows open
floor there, so it reads as the chassis rocking on uneven floor with one
diagonal unloaded, but contact with something outside the camera's view is
not ruled out (the lidar was off by then). The detector is tested in
`test_control.py`, not yet on the robot.

## The two IMUs

Measured 2026-11-30: each is good where the other is weak.

- **Moving**, the OTOS is right: 0.07 % and 0.2 degrees scatter against the
  camera over runs with several turns. The hub IMU (BNO055, its own fusion)
  wanders against it by up to 0.03 degrees/s; the two were 1.8 degrees apart
  after four full turns and 3 m of driving.
- **At rest**, the hub IMU is right: 10 minutes still, its heading did not
  change at all, while the OTOS crept 0.2 degrees.

So the OTOS gyro is the heading, and the hub IMU is used two ways. When the
wheels have been stopped for a second and the hub's gyro reads under
0.4 degrees/s, heading changes from the OTOS are dropped (`otos_creep_dropped_deg`
in `/xdrive/status`). And the two are compared all the time:
`otos_minus_hub_deg`, `drifting_apart_deg_s` (20 s average); over
0.15 degrees/s the status note says `IMUs disagree` and the log warns. At
rest for more than 6 s the node also recalibrates the OTOS gyro if its drift
is over 0.01 degrees/s, at most once a minute.

## Obstacle guard

`/scan` (lidar on vidar) limits translation: nothing closer than 0.5 m to the
lidar in the direction of travel (+-40 degrees), slowing from 0.9 m. A goal
does not move without a scan less than 1 s old; the gamepad still does.
`--guard off` disables it. The lidar is 40 cm up: it does not see low things.

## Tuning without a redeploy

`/etc/default/xdrive-base` on thor may hold `XDRIVE_BASE_ARGS="..."`, added
to the node's arguments at the next `systemctl restart xdrive-base`.
`pis/deploy_base.sh` pushes the Python files and restarts;
`pis/tools/track_test.sh "ARGS"` runs a fixed set of short moves and prints
tracking numbers.

**Do not step all four wheels hard.** On 2026-11-30 a wheel PID test
(`pis/tools/wheel_pid_test.py`: 0 to 300 counts/s on all four at once) with
PID 80, 12, 0 pulled the supply down: thor and heimdall rebooted and vidar
stayed off until power cycled. 40, 12, 0 survived the same step. The node
ramps every command (0.5 m/s^2), which is far gentler.
