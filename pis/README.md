# X-drive robot: Raspberry Pis

SD cards and Ansible for the Pis on the robot. The roles, the `ansible` SSH key,
the secrets and the card-flashing script are the garage ROS fleet's, used in
place from the home-network repo
(`proj/home-projects/busboom-home-network`, `services/ros/`). This directory
holds only what is specific to this robot: its inventory, its own roles, and a
flash wrapper. The two repos must sit side by side under `proj/`.

## The Pis

| Name | Hardware | Job | Wi-Fi (Robot_Garage) | Wired (robot) |
|---|---|---|---|---|
| `heimdall` | Pi 4 | Camera (IMX296 global shutter, CSI) | 192.168.4.155 | 10.77.0.155 |
| `thor` | Pi 4 | Motion control (REV Hub), navigation | 192.168.4.156 | 10.77.0.156 |
| `vidar` | Pi 5, 8 GB | Lidar (RPLIDAR C1), 3D camera (Orbbec Gemini 2), both USB | 192.168.4.144 | 10.77.0.144 |
| `tyr` (held) | | Third Pi, if added | 192.168.4.157 | 10.77.0.157 |

Ubuntu 24.04, ROS 2 Kilted, `ROS_DOMAIN_ID` 42 (the garage fleet's domain).
Logins: `ansible` (key, NOPASSWD sudo), `jtl` (key), `ros` (after Ansible).

`vidar` is the garage fleet's Pi 5, moved onto the robot with its card and its
garage Wi-Fi address. The garage inventory still lists it; while it is on the
robot, do not run the garage's wired play on it (that puts 192.168.5.144/23,
the Wi-Fi's own subnet, back on the robot's cable).

## REV Hub

thor drives the REV Expansion Hub (REV-31-1153) over its mini USB port. Every
port's pin order, voltage and current limits, and how to connect motors,
encoders, I2C, digital, analog and servo devices are in
[design/vendor/rev/PINOUT.md](../design/vendor/rev/PINOUT.md). The hub is a
3.3 V logic device. Read that file before wiring a new device or writing code
for a port; the pin order there is from REV's Control Hub diagram and is not
yet checked on this hub with a meter.

## Driving: xdrive_base (since 2026-11-30)

thor runs `xdrive-base.service` in place of the fleet's `revhub.service`:
OTOS and hub IMU odometry (`/odom`, TF `odom -> base_link`), body velocity
from the gamepad, go-to-a-pose at a speed, hold when stopped, lidar guard.
Everything about it, its calibration and what it achieves is in
[xdrive_base/README.md](xdrive_base/README.md).

```bash
./pis/play.sh playbooks/xdrive_base.yml --limit thor     # install
./pis/deploy_base.sh                                     # quick push of the Python files
./pis/thor.sh '/opt/xdrive_base/xd status'               # any command on thor
./pis/thor.sh '/opt/xdrive_base/xd goto 0.3 0 0 --base --v 0.1'
```

To go back to revhub.service: `install_xdrive_base: false` and
`xdrive_run_revhub: true` in thor's host_vars, `sudo systemctl disable --now
xdrive-base` on thor, then the garage play.

## SLAM (since 2026-11-30)

slam_toolbox on vidar (`xdrive-slam.service`, role
`pis/ansible/roles/xdrive_slam`): `/scan` plus xdrive_base's odometry gives
`/map` and `map -> odom`. First map, after four full turns at three spots a
metre apart: [slam/maps/garage_20261130.png](slam/maps/garage_20261130.png)
(6.4 x 5.5 m, 3 cm cells; `.pgm` and `.yaml` beside it load in nav2's map
server). The robot came back to within 4 cm of its start in the map. On vidar,
`/var/lib/xdrive_slam/` has the pose graph (`garage_20261130.posegraph`,
`.data`) and a bag of `/scan`, `/odom`, `/tf` from that run (the bag was
still recording when vidar lost power, so it may need `ros2 bag reindex`).

```bash
ssh vidar 'source /opt/ros/kilted/setup.bash; ROS_DOMAIN_ID=42 python3 -' < pis/tools/map_grab.py > map.json
uv run --with numpy --with pillow pis/tools/map_save.py map.json pis/slam/maps/NAME
```

The role (`playbooks/xdrive_slam.yml`) was run on vidar 2026-11-30 after the
power cycle: `xdrive-slam.service` starts at boot with an empty map (it does
not load the saved pose graph). `ros2 topic list` on vidar often fails to
show `/map`; `map_grab.py` gets it anyway. `nav2_map_server`'s `map_saver_cli` and
slam_toolbox's `save_map` service both failed on vidar, which is why
`map_grab.py` exists.

## OTOS and rotating in place (2026-11-29, before xdrive_base)

The SparkFun OTOS is on the hub's I2C port 0 (address 0x17), read through the
hub by thor. These tools talk to the hub themselves, so they stop the drive
services while they run. `spin_test.sh` still stops `revhub.service`, not
`xdrive-base.service`: stop that by hand first, or use `xd` instead.

| Tool | What |
|---|---|
| `tools/otos_probe.py` | Is the OTOS there; versions, status, pose for a few seconds. Wheels do not run |
| `spin_test.sh out.csv ...` | Runs `tools/spin_test.py` on thor: rotate and translate in steps, log OTOS, hub IMU and encoders, optionally hold the centre of rotation in place with the OTOS |
| `tools/spin_fit.py out.csv` | From that log: where the OTOS is relative to the centre of rotation, and how far the centre wandered (`uv run --with numpy`) |
| `tools/tag_record.py` | On buzzkill: AprilCam's fixes of one tag as CSV with timestamps |
| `tools/otos_cam_fit.py spin.csv tag.csv` | OTOS scale and position relative to the tag, from a spin log and a tag log of the same run |

Measured on the garage floor, 2026-11-29 (OTOS bolted down that day):

- **OTOS angle scale**: reads 0.75 % high. Angular scalar -7 (0.993) brought
  it to within 1 degree of the lidar over 5 turns. The hub IMU reads 0.8 % low.
  The scalar is lost at power-off, so it is written at every start.
- **OTOS gyro calibration** needs the robot dead still: one taken right after
  the drive services stopped left a 3.2 deg/s bias. `spin_test.py` checks the
  drift after calibrating and repeats.
- **OTOS position**: 206 mm from the centre of rotation, (205.1, 21.1) mm in
  the sensor's own axes, the same clockwise and counter-clockwise. Robot
  forward is about -43 degrees in the sensor's axes (from one short open-loop
  move), which puts the sensor about 136 mm ahead and 155 mm left of the
  centre of rotation. Not yet tied to the frame or the tag: that is the
  camera test on the table. The OTOS linear scale is not checked.
- **Open loop**, all wheels at 400 counts/s (47 deg/s): the centre creeps 18 to
  28 mm per turn in a steady direction that depends on the turn direction.
- **With position hold** (the command below): centre within 2.5 mm rms, 6 mm
  at worst, under 3 mm net after 5 turns, as measured by the OTOS itself.
  **That is not the truth**: the lidar scans before and after those 5-turn
  runs put the robot 58 and 68 mm from where it started, and the overhead
  camera sees the centre move about 25 mm (uncorrected for tag height) per
  turn with hold on, opposite ways for the two turn directions. The OTOS
  does not see part of its own motion while turning, so holding on it does
  not hold the robot.
- 8.2 encoder counts per degree of robot rotation; wheels track each other
  to 0.3 %.

```bash
./pis/spin_test.sh spin.csv --seq 400:38 --hold 3 --hold-ki 1.5 \
    --r 0.2051,0.0211 --minv=956,-962,-973,-1045 --otos-scalars=0,-7
uv run --with numpy pis/tools/spin_fit.py spin.csv
```

`--seq=-400:38` turns the other way (counter-clockwise from above).

### Against the overhead camera (AprilCam, buzzkill camera 7), 2026-11-29

The robot carries AprilTag 36h11 number 62. `tools/tag_record.py` records
AprilCam's fixes of it (about 1 a second at that camera's resolution, 0.2 mm
noise standing still); `tools/otos_cam_fit.py` fits a moving run. The numbers
here are from a stop-and-go run (ten 45 degree steps each way, four straight
legs, 25 stationary points), which does not depend on timing.

- **Angle**: camera yaw = 0.9998 x OTOS heading with angular scalar -7,
  0.28 degrees scatter. The scalar is confirmed.
- **Distance**: the camera sees 1.29 x the OTOS's distance before the tag's
  height is allowed for. Tag 62 is registered in AprilCam at 43.7 cm and the
  camera is 229.7 cm up, so the camera overstates by 1.235, and the OTOS
  reads 4.3 % short: linear scalar +43 (`--otos-scalars=43,-7`). AprilCam's
  own scale agreement for this camera is 1.019, so take this as good to
  about 2 %.
- **OTOS position in the tag's axes**: (-168, +140) mm, 219 mm from the tag
  centre; the OTOS x axis points +134.5 degrees from the tag's x axis. Cross
  check: the OTOS's own 206 mm from the centre of rotation x 1.043 = 215 mm,
  and the tag is within about 1 cm of that centre.
- **Fit quality**: 12 mm rms, 16 mm worst, against 0.2 mm camera noise. An
  OTOS position error proportional to heading (about 3.4 mm per radian) takes
  it to 7 mm; different x and y scales do not help. Not explained yet.

## Network

- **Wi-Fi**: every Pi is on `Robot_Garage` with a static address. Wi-Fi has the
  default route and DNS.
- **Wired**: the Pis' Ethernet ports go to a switch on the robot (no router,
  no DHCP). That is its own network, **10.77.0.0/24**, static, last octet the same as the Wi-Fi
  address, no gateway. It is not the garage's wired range (192.168.5.N):
  that range is the same /23 as the Wi-Fi, and putting it on a cable that does
  not reach the garage would cut the Pi off from the garage.

## Files

| Path | What |
|---|---|
| `flash.sh` | Flash a card for a host in the inventory (wraps the garage `scripts/flash-pi-card.sh`) |
| `play.sh` | `ansible-playbook` with the garage secrets in the environment |
| `askpass.sh` | Password dialog for `sudo` when `flash.sh` runs without a terminal |
| `ansible/ansible.cfg` | Points at the garage roles and key |
| `ansible/inventory/` | `hosts.ini`, `group_vars/all.yml`, `host_vars/<name>.yml`: what each Pi runs |
| `ansible/playbooks/site.yml` | Wi-Fi, one reboot on a new card, wired network (`wired.yml`), the garage `site.yml`, then the robot-only roles |
| `ansible/roles/rplidar/` | Robot-only role: RPLIDAR driver built from Slamtec's source, `/dev/rplidar`, service started on plug-in. Publishes `/scan` |
| `ansible/roles/xdrive_base/` | Robot-only role: the drive node (`xdrive_base/`), `xdrive-base.service`; turns revhub.service off |
| `ansible/roles/xdrive_slam/` | Robot-only role: slam_toolbox on the lidar's Pi, `xdrive-slam.service` |
| `xdrive_base/` | The drive node's code, tests and README |
| `slam/maps/` | Saved maps |
| `thor.sh`, `deploy_base.sh` | Run a command on thor (or `-H` another Pi); push xdrive_base and restart |
| `ansible/roles/orbbec/` | Robot-only role: Orbbec depth camera driver built from source, `orbbec-camera` service, mounting transform. Publishes `/camera/...` |

## Flash a card

```bash
./pis/flash.sh --detect                                  # find the card
./pis/flash.sh heimdall -d /dev/diskN --confirm /dev/diskN
```

The card boots with the hostname, the Wi-Fi address and the `ansible` account.
ROS is installed by Ansible, not put on the card. Label the card.

## Deploy

```bash
# once on this Mac:  pipx inject ansible passlib   (the ros account's password hash)
#                    pipx install vcstool && pipx inject --force vcstool "setuptools<81"
# once per session, in the home-network repo:
#   dotconfig key load ansible     decrypts config/files/ansible
#   dotconfig load main            writes .env (Wi-Fi and ros passwords)
./pis/play.sh playbooks/site.yml --limit heimdall
./pis/play.sh playbooks/rplidar.yml --limit vidar        # one role (also wired.yml, orbbec.yml)
cd pis/ansible && ansible heimdall -m ping                # ad-hoc
```

`play.sh` is `ansible-playbook` with the two passwords read from the garage
`.env` (which does not `source` cleanly, 2026-11-29).

## Golem: the robot's name, address and web page (2026-11-30)

The robot is **Golem**, 192.168.4.100. **heimdall is the front door** (since
the evening of 2026-11-30; it was thor for a few hours): Golem's address is a
second address on heimdall's Wi-Fi, and heimdall's nginx is the only thing a
browser talks to. heimdall has no sensors now (its camera was removed) and
its Wi-Fi is much faster than thor's (a 230 kB point cloud: 0.08 s through
heimdall, 0.6 s through thor). thor does motion control; vidar does SLAM and
the 3D camera. Everything between the Pis goes over the wired network.

**http://192.168.4.100/** (or `http://golem.home/` once the name is in DNS):
colour, depth, depth over colour, lidar on colour, the SLAM map with the live
scan and the robot drawn to scale, a point cloud with the lidar ring, and the
drive status. It reads ROS topics, so it runs next to SLAM and the drive
node (the 3d-camera app cannot: it opens the devices itself).

| Path on Golem | Served by |
|---|---|
| `/` | heimdall, nginx: `pis/golem_web/www/index.html` |
| `/drive/status.json` | thor: the file `xdrive_base` writes twice a second (`--status-file`), served by a small nginx on 10.77.0.156:8082 |
| `/api/...` | vidar, `golem-sensor-api.service` (`pis/golem_web/sensor_api.py`, port 8081) |

**Navigation** (2026-12-01): `pis/golem_web/navigator.py` runs inside the sensor API on vidar,
10 times a second, in the shop frame (see `gridmap.py`). It plans on a 5 cm grid made of the area
drawn as allowed (`/var/lib/golem_grid/allowed.npz`, from `pis/tools/grid_draw.py import`, copied
to vidar by hand), the lidar count grid's solid cells, and what the lidar and the depth camera see
now; rounds the path's corners; follows it by pure pursuit, publishing `/cmd_vel_direct`; and
checks the 2 m of path ahead every tick, planning again or stopping when something is in the way.
Its pose in the shop does not come from SLAM (whose map bent within minutes and put walls across
the aisles): `Localizer` keeps an odometry -> shop transform, nudged three times a second so the
lidar scan lies on the count grid's solid cells, and finds it from scratch by fitting one scan to
the whole grid. When the wheels lose grip (no progress for 2.5 s) it travels turned 35 degrees to
one side, then the other, then 70; a brief 'in hand' from the lift detector (bumps set it off) is
waited out for 8 s before the goal is dropped. The page's Drive tab sends a clicked point to `POST /api/nav/goto {x, y}`; the
Routes tab runs `POST /api/nav/tour`; `POST /api/nav/stop`; `GET /api/nav` is the state the page
draws. Tools: `pis/tools/nav_run.py` (run and chart), `pis/tools/nav_snap.py` (picture of what
the navigator sees). The drive node's own lidar guard is now 0.33/0.50 m (role `xdrive_base`).

Deploy: `./pis/play.sh playbooks/golem_web.yml` (role `golem_web`;
`golem_web_front` and `golem_ip4` in heimdall's host_vars, `golem_web_status`
in thor's, `golem_web_api` in vidar's). The drive status goes through a file, not a ROS topic, because
thor's `/xdrive/status` and `/odom` did not arrive in the sensor API's node
on vidar while `ros2 topic echo` there received them (not explained).

The 3D camera was moved on 2026-11-30: 101 mm above the floor (Eric), still
upside down, looking up about 11 degrees (`orbbec_mount_pitch`, from fitting
the floor in the depth data, not measured). Its distance ahead of the
robot's centre has not been measured since the move (0.20 m assumed).

## Looking at it, the older way

heimdall's web_video_server shows any image topic on the ROS domain:

- heimdall's camera: `http://heimdall.home:8080/stream_viewer?topic=/heimdall/camera0/camera/image_color`
- 3D camera colour (vidar): `http://heimdall.home:8080/stream_viewer?topic=/camera/color/image_raw`

## Different from a garage Pi

- Wired network is the robot's own subnet (above), set with `wired_ip4` and
  `wired_prefix` in the inventory.
- No XFCE/VNC desktop (`configure_desktop: false`).
- `rplidar` and `orbbec` roles (not in the garage project). Both build their
  driver from source at a pinned commit: Ubuntu's `ros-kilted-rplidar-ros`
  cannot start a C1 scan, and there is no Kilted package for the Orbbec.
- The 3D camera is mounted upside down (2026-11-29): `orbbec_upside_down: true`
  on vidar publishes `base_link` -> `camera_link` with a half turn, so depth
  and point cloud are the right way up in the robot frame. Images are not
  rotated.
- `thor` has baldur's X-drive calibration (baldur drove this robot before).
  Baldur and thor must not run at the same time: both use `/cmd_vel`.

## Not done yet

- Going to a point in the MAP frame (xdrive_base takes odom-frame goals), path
  planning (nav2), and reloading a saved map to localize in it.
- Low obstacles: the lidar is 40 cm up. The depth camera (vidar) and
  heimdall's forward camera are not used for avoidance yet.
- OTOS distance scale varies by a few percent over this floor
  (xdrive_base/README.md); a tape-measure run would fix its average.

- Mounting positions (vidar host_vars) are part measured, part fitted:
  `base_link` is the robot's centre at floor level. Lidar: centre, zero angle
  to the rear (yaw 180; the fit said 176). Camera: 31 cm up, centred. Not
  measured: the lidar's height and the camera's distance ahead of centre
  (0.20 m, from matching depth data to the scan). The two sensors agree to a
  few cm with these, with a few degrees of rotation left over.
- The 3d-camera project's web app (Fusion view, `http://192.168.4.144:8000/`)
  opens the lidar and the camera itself, so it cannot run next to these ROS
  drivers on the same devices. To switch to it on vidar (it needs the same
  USB 2 allowances as the ROS driver, or depth never arrives):

  ```bash
  sudo systemctl stop xdrive-slam rplidar orbbec-camera
  sudo systemd-run --unit=3d-camera-viewer --working-directory=/opt/3d-camera \
    /opt/3d-camera/.venv/bin/3d-camera --host 0.0.0.0 --port 8000 \
    --upside-down --no-ir --color 640x360@15 --depth 640x400@15
  # and back:
  sudo systemctl stop 3d-camera-viewer && sudo systemctl start orbbec-camera rplidar xdrive-slam
  ```
- heimdall's camera node stalled once while its services stayed "active"
  (2026-11-29); the garage watchdog did not restart it.
- heimdall showed under-voltage twice on 2026-11-29 (none in the hour after
  its power cycle) and froze when it compiled the lidar driver with four
  jobs. `/opt/rplidar_ws` and the udev rule are still on it, unused.
- DDS between the Pis is not pinned to the wired network yet; only thor's
  drive services list heimdall's wired address as a peer.
- Navigation (slam_toolbox, nav2) on thor.

## Change log

- 2026-11-30 (afternoon, Claude with Eric): **wheel speed loop reworked, hub firmware updated.**
  - The hub's velocity PID winds up: a wheel held 2 s at 200 counts/s and let go came back at
    1000 to 1100 (5x) for 0.65 to 1.5 s, with 20,6,0 and with the hub's own 10,3,0. Charts and
    data: `pis/scratch/` (`pis/tools/plot_tests.py` makes them).
  - **Hub firmware 1.7.2 -> 1.8.2** (adds feed-forward to the firmware loop), flashed from
    vidar with `pis/tools/hub_flash.py`. It cannot be done from thor: **resetting the hub
    cuts power to thor and heimdall** (both rebooted on every reset pulse; vidar did not), so
    the two Pi 4s appear to run from the hub's +5 V outputs, which are rated 2 A together
    (PINOUT.md). Not confirmed by looking at the wiring. That would also explain why they
    reboot when the motors pull hard.
  - Motors characterised on the floor, turning in place (`pis/tools/wheel_sysid.py`,
    `wheel_sysid_fit.py`): kS 0.87 V, kV 3.97 mV per count/s, kA 0.160 mV per count/s^2
    (40 ms), top speed about 2690 counts/s at 11.6 V; all four wheels within 2 %.
    Translating takes about twice the friction voltage (1.5 to 2.0 V; about 2.5 V to start).
  - Firmware PIDF (`pis/xdrive_base/pidf.py`, `--wheel-pidf`): REV's recipe (1.22, 0.122, 0,
    12.18) left the wheels at 66 % of their commanded speed; 20, 2 tracked but still came
    back at 2.6x after a hold, 20, 1 at 1.6x; and with no friction term small commands do
    nothing for seconds. Kept as the fallback (`xdrive_base_wheel_loop: hub`).
  - **In use: `control.WheelLoop` in the node** (`xdrive_base_wheel_loop: host`): the measured
    model as feed-forward, friction by how much of the motion is translation, a small
    proportional term, no integral. Tracking moves: all reached in 2 to 4 s, mean 17 mm off
    the reference while moving. Not yet held by hand on the floor.
  - Two brown-outs on the way, both mine, from untested wheel-loop gains (a gain tripled
    without a free-running check; an integral added without a model). Rule since: measure
    the plant first, one change at a time, charts of every run.
  - Lift detection (`control.LiftDetector`, hub IMU): two real lifts caught, heights rough
    (+0.55 m and -1.37 m for a bench of about 0.9 m). `xdrive_base_lift_action: stop` cuts
    the wheels while a hand has the robot and asks vidar to start a new SLAM map on set-down
    (`POST /api/map/reset`).
  - Since 1.8.2 the hub's I2C reads of the OTOS and IMU sometimes take 150 to 700 ms
    (logged as `slow tick`); not fixed. The idle gyro recalibration no longer runs with a
    goal active (it blocks the loop for 1.7 s).
  - vidar's colour stream is YUYV now: MJPG frames arrived corrupt on its USB 2 link.
  - vidar (Pi 5) does not restart after a supply dip; the Pi 4s do. Its logs just stop.

- 2026-11-30 (overnight, Claude): xdrive_base written and deployed on thor
  (replaces revhub.service there); slam_toolbox installed on vidar and a first
  map made. **Brown-out at 06:50 UTC**: a wheel PID step test (all four wheels
  0 to 300 counts/s at once, PID 80, 12, 0) pulled the supply down; thor's
  kernel logged "Undervoltage detected", thor and heimdall rebooted and came
  back by themselves, vidar did not come back. The hub kept running. Battery
  read 11.6 V before and after.

- 2026-11-29: vidar (garage Pi 5) added with the lidar and the 3D camera.
  Its `ansible` key was still the revoked one; rotated with the garage
  `bootstrap.yml`. eth0 changed from the garage's 192.168.5.144/23 to
  10.77.0.144/24. Lidar driver built; `/scan` at 10 Hz.
  Depth camera driver built; colour, depth and point cloud at 15 Hz. The
  camera is on a USB 2 link, so vidar runs it with infrared off and small
  profiles (host_vars). It is in a blue USB 3 port; the USB-C adapter on
  its cable is the suspect (Eric). A USB-A to USB-C cable rated for USB 3
  should lift that.
- 2026-11-29: thor's deploy needed `pipx install vcstool` and
  `pipx inject --force vcstool "setuptools<81"` on this Mac (the garage's
  fleet-package collection stops the whole playbook without a working `vcs`).
- 2026-11-29: heimdall deployed (camera works: `/heimdall/camera0/camera/image_color`,
  viewer on `http://heimdall.home:8080/`). thor flashed and deployed.
- 2026-11-29: directory created. Names and addresses reserved in the
  home-network repo and on sajak (`heimdall.home`, `thor.home`, `tyr.home`).
  heimdall's card flashed by Eric (Ubuntu 24.04.5); first boot OK on Wi-Fi.
