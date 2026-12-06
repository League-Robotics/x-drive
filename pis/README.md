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
| `vidar` | Pi 5, 8 GB | Lidar (RPLIDAR C1), 3D camera (Orbbec Gemini 2, USB 3), both USB | 192.168.4.144 | 10.77.0.144 |
| `tyr` (held) | | Third Pi, if added | 192.168.4.157 | 10.77.0.157 |

Ubuntu 24.04, ROS 2 Kilted, `ROS_DOMAIN_ID` 42 (the garage fleet's domain).
Logins: `ansible` (key, NOPASSWD sudo), `jtl` (key), `ros` (after Ansible).

`vidar` is the garage fleet's Pi 5, moved onto the robot with its card and its
garage Wi-Fi address. The garage inventory still lists it; while it is on the
robot, do not run the garage's wired play on it (that puts 192.168.5.144/23,
the Wi-Fi's own subnet, back on the robot's cable).

## Voice agent (since 2026-12-05)

`xdrive-voice.service` on heimdall (role `xdrive_voice`, source
[voice_agent/agent.py](voice_agent/agent.py)): Claude behind the phone app
([../phone/README.md](../phone/README.md)). The phone hears "Hey Golem ..." and hands
the conversation to it; it reads the robot and drives it (inside tags, under camera 7,
points, turns, nudges, find myself, tour, stop) through Golem's page, and its log is the
page's Voice tab (nginx `/voice/` -> 127.0.0.1:8095). The API key is
`ANTHROPIC_API_KEY` in this repo's `.env`; `play.sh` passes it to the role, which
writes `/etc/xdrive_voice.env` (root, 0600).

```bash
./pis/play.sh playbooks/xdrive_voice.yml --limit heimdall   # agent
./pis/play.sh playbooks/golem_web.yml --limit heimdall      # page and /voice/ route
curl http://192.168.4.100/voice/status
```

## Robot health (since 2026-12-05)

Role `golem_health` (`./pis/play.sh playbooks/golem_health.yml`, source [golem_health/](golem_health/)).
Every Pi runs `golem-beacon.service`: every 5 s it sends heimdall (10.77.0.155:8097, UDP, wired)
its uptime and power flags (`vcgencmd get_throttled`), and logs any change of the flags to its
own journal. heimdall's `golem-health.service` counts a Pi as down after 15 s without a beacon,
checks vidar's sensor API and thor's drive status, serves `http://golem.home/health.json`, and
appends every change to `/var/log/golem_health.jsonl`. The page shows a banner from it (red: a
Pi or a service is down; orange: under-voltage since boot).

Why: "the lidar is not running" turned out to be vidar off the network (2026-12-05: its boot
log ended with no shutdown, i.e. power lost or hard reset; it rebooted at least twice that
evening). The first hour of the health log caught heimdall going under-voltage twice on a
battery reading 11.5 V.

AprilCam's own installer had put `aprilcam-bridge@0` and `@1` on vidar (libcamera to
v4l2loopback, for CSI cameras vidar no longer has); they restarted every 2 s. Disabled and
stopped 2026-12-05 (Eric: the AprilCam bridge is to be done another way). `aprilcamd` still runs.

## Shared student login (since 2026-12-05)

Role `shared_login` (`./pis/play.sh playbooks/shared_login.yml`): account `student` on all three
Pis, passwordless sudo, key only. The key is published on purpose (Eric: the robot does not have
to be secure; students' agents must get onto all three Pis and change them): private half and
instructions on the Robot Garage wiki, `http://robot-garage.home/robots/x-drive/access`. Only the
public half is in this repo (`roles/shared_login/defaults/main.yml`); the repo is public, so keep
it that way. The robot's own plays run with it:
`ANSIBLE_PRIVATE_KEY_FILE=~/.ssh/golem_shared ansible-playbook -u student playbooks/golem_web.yml`.
To revoke, change `shared_login_keys` and run the play.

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
- **ROS (DDS) stays on the wire** (since 2026-12-02, Eric: internal ROS traffic must not go out
  over the radio). Role `ros_wired` (`./pis/play.sh playbooks/ros_wired.yml`): every Pi has
  `/etc/ros/fastdds_wired.xml`, a Fast DDS default profile whose only transports are UDP on `eth0`
  and `lo` (an interface allowlist) plus shared memory (not on thor, whose drive node was UDP-only
  before). Every systemd service gets it through `DefaultEnvironment` in
  `/etc/systemd/system.conf.d/ros-wired.conf`, logins through `/etc/environment`. After it: Wi-Fi
  traffic from all three Pis 0 kB/s at rest (vidar sent 400 kB/s before), every ROS socket bound
  to 10.77.0.N or 127.0.0.1, the navigator on vidar still drives the node on thor. The depth
  camera's process keeps two sockets on the Wi-Fi address that are not DDS ports (the Orbbec SDK's
  own, by the look of it). A machine off the robot sees no ROS topics now: anything that has to
  cross (a laptop, the garage fleet) needs a bridge on one Pi set up for it, not yet done.

## heimdall's USB camera: tags (2026-12-02)

Eric fitted a USB camera to heimdall: Microdia/Sonix "USB 2.0 Camera" (USB 0c45:636b), MJPG or YUYV
up to 1920x1080, looking straight down at the floor ahead of the robot (the front wheels, the depth
camera and its cable are in the bottom of the picture).

`golem-tags.service` (`pis/golem_web/tag_camera.py`, role `golem_web` with `golem_web_tags` in
heimdall's host_vars) reads the camera directly and finds AprilTags with OpenCV's AprilTag
dictionaries, families **25h9** (the datum marks, `slam/datums.md`) and **36h11** (the robot's own
tag, floor tags). Eric, 2026-12-02: for the robot's own cameras, read the camera straight and use
our own detector; AprilCam is for the garage's other cameras.

- http://golem.home/tags/tags.json: the latest frame's tags (family, id, centre and corners in
  pixels, side in pixels) and `seen`, each tag's last sighting in the past minute.
- http://golem.home/tags/frame.jpg: the frame with the tags outlined, twice a second.
- 1920x1080, about 2.3 frames a second (detection 140 ms, the Pi 4's CPU about 1.4 cores).
- Mounting (Eric, 2026-12-02): the camera is on the robot's centreline, 13 inches (0.330 m) up; the
  middle of its picture (960, 540) falls on the floor **25 cm ahead of the centre of rotation**
  (measured with floor tag 14 centred, `pis/tools/tag_centre.py`). Near the bottom of the picture
  about 0.25 mm per pixel (from strafing over the chalk line, `pis/tools/line_measure.py`).
- Not done: lens calibration (`pis/tools/floor_cam_cal.py`, ChArUco 5x5, DICT_5X5_100, 37/28 mm),
  so positions away from the middle of the picture are not yet in millimetres. Exposure is the
  camera's automatic.

**Floor camera calibration** (`pis/tools/floor_cam_cal.py`, `pis/slam/floorcam_cal.json`), from a
ChArUco board (5 x 7 squares, DICT_5X5_100, 37/28 mm; Eric said 5x5, the overhead camera showed
5x7) lying flat in front of the robot, 142 views made by moving the robot. Flat views alone cannot
separate focal length from height, so the focal length is fixed (1376 px) to put the lens 13 in
above the floor (Eric); the floor scale does not depend on that: 0.24 mm per pixel, set by the
board's squares. Lens 22.5 cm ahead of the centre of rotation, 5 degrees forward of straight down;
sees the floor 14 to 40 cm ahead and about 25 cm either side. One try with the board propped 3 in
did not help (one tilt only; the fit collapsed). With it, tags.json gives each tag and line
`floor_m` ([ahead, left] of the centre of rotation, m), lines also `floor_angle_deg`, `offset_m`.

**Ceiling camera** (2026-12-02): an AUKEY PC-LM1E on heimdall looking up, **6 cm ahead of the
centre of rotation** (Eric). Ceiling marks are AprilTag 25h9 like the wall tags. Same reader,
`golem-ceiling.service`, 25h9 only, no lines: http://golem.home/ceiling/tags.json and
`frame.jpg`. 1920x1080 at about 7 frames a second. First look: tags 12 and 13 (from shop
(0.38, 0.05)). Not calibrated; the ceiling lights saturate parts of the picture. The role runs one
reader per entry in `golem_web_tag_cameras` (heimdall's: `tags` the floor camera, `ceiling`).

AprilCam was installed on heimdall first (0.20261103.1, `aprilcamd.service`) and read the floor
tag as 36h11 #14, but it detects only 36h11 and ArUco 4x4, not the 25h9 datums. It is stopped and
disabled (`systemctl enable --now aprilcamd` brings it back) so it does not fight over the camera.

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
| `ansible/roles/ros_wired/` | Robot-only role: the Fast DDS profile that keeps ROS traffic on the wired network |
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

**The floor** (2026-12-02): the shop floor is uneven and the frame is rigid, so in places the robot
stands on three wheels and the fourth spins. `pis/tools/floor_map.py` maps that and the navigator
uses it.

- Survey: `pis/tools/nav_run.py NAME --tour --spin --spacing 0.35` drives the tour with a full turn
  on the spot at every stop. Turning on the spot all four wheels are asked for the same speed and a
  wheel carrying no weight runs ahead, so (fl + rr) - (fr + rl) of the wheel speeds against heading
  shows which diagonal is light. It goes as sin 2(heading - head): `head` (and every quarter turn
  from it) is the heading at which all four wheels bear, the swing in counts/s is how bad the place
  is (about 150 is a wheel in the air). Stops surveyed twice gave the same heading within about 5
  degrees at five of six; flat stops read flat both times.
- `floor_map.py fetch NAME`, `build NAME...`, `push`: logs to `pis/scratch/data/`, the fit to
  `pis/slam/floor/floor.npz` and `floor.png`, the chart to `pis/scratch/floor_map.png`, then both
  files to vidar's `/var/lib/golem_grid/`. 38 stops on 2026-12-02; 13 uneven (swing over 45).
- The navigator (`floor_at`, `refresh_floor`): where the swing is over `align_at` it turns to the
  nearest quarter turn of `head` to its direction of travel and holds `v_rough` (0.18 m/s).
  `POST /api/nav/floor {use, v_rough}` switches it; `GET /api/nav/floor.png` is the page's overlay.
- Laps of the twelve-stop tour (`pis/tools/lap_practice.sh NAME VMAX [--no-floor]`, numbers in
  `pis/scratch/data/laps.txt`), with against without: wheels slipping 28 % of driven time against
  42 % (0.20 m/s) and 28 % against 45 % (0.35 m/s); no-grip recoveries 3 against 6 and 7 against 10.
  One lap each. A higher top speed did not shorten the lap: about 100 s of each goes on no-grip
  recoveries and 50 to 90 s on waits where the depth camera's marks leave no path in the west aisle.
- **Second round, same day: what the lost grip really was.** Of the 20 no-grip events in the two
  0.35 m/s laps, 16 were diagonal moves across the body with only one diagonal pair of wheels
  driving (asked: 512, 27, 11, 530 counts/s). An X-drive moving along its own x or y pushes with
  all four wheels; moving diagonally two push, and on uneven floor one of the two is often in the
  air. The navigator now (`drive4`): faces the point it is driving at; slows to a creep when the
  move is over 35 degrees off a body axis; squares up to the floor by at most 20 degrees
  (`FLOOR_SNAP`); on no grip tries 20 degrees either way, then a quarter turn (`RECOVER`).
  `nav_run.py --diagonal` is the old behaviour.
- Blocked waits: depth marks within 0.6 m and out of the camera's view expire after 5 s (they can
  never be looked at again; they held the west aisle shut for 25 s at a time); a mark needs two
  frames; while blocked the robot turns on the spot to look; `/var/lib/golem_grid/blocked.jsonl`
  records what was in the way.
- Laps after that (top speed 0.40 m/s, 0.35 over uneven floor, `--flyby`: stops but the last are
  passed within 25 cm without stopping): 98 s and 105 s, against 265 s before; no-grip recoveries
  0 and 1 against 7; no blocked waits to speak of. `floor_map.py stats` now says what held the
  speed down (`held_by_s`): of a 98 s lap, bends 26 s, tight places 16 s, diagonal moves 15 s,
  speeding up 12 s, turning to face 10 s. The slowing for bends and tight places was loosened
  (`k_room`, `bend_min`, `bend_span`). Wheels still slip about 28 % of driven time, 45 % on the
  uneven patches. The drive node's own limit is 0.40 m/s (`--v-max`), not raised.
- **Path following** (evening of 2026-12-02; Eric: "terrible"). The follower was pure pursuit: aim
  at a point 22 to 50 cm ahead on the path. Now (`track`, default; `nav_run.py --pursuit` for the
  old one): velocity along the path's direction just ahead, plus a pull straight back to the line
  (`K_CROSS` 2 m/s per m, at most `PULL_MAX` 0.15 m/s), worked out for where the robot will be
  `LAG` 0.25 s on, and the body-frame command turned by the turn it will have made by then. The
  nav log has `off` (m off the path) and `limit`; `floor_map.py stats` reports both. One lap each
  at 0.40 m/s: 10.2 cm rms off the path (21 cm at the 95th percentile) against 14.6 (24.5). Still
  poor. The larger part is not the follower: asked for more than 0.1 m/s, the robot made under half
  of it 28 % of the time and moved more than 20 degrees off the asked direction a third of the
  time (wheels slipping); worst in the west aisle (under half speed 47 % of the time).
- A jolt at 0.4 m/s read as a 0.37 m lift lasting 2.3 s; the lift hook reset the map, which
  restarts the sensor API, which dropped the lap and the robot's place, and by the front door the
  whole-grid fit was not sure enough to get it back. The hook now needs the lift to last 3 s.
  `POST /api/nav/fit {x, y}` takes a hint: a fit within 0.6 m of it is accepted at a lower score.
- A click on the page's Drive map replaces a running lap's goals (it happened during the laps).
- **Compass** (Eric, 2026-12-02): shop +x is true north (the yard door's wall), +y is true west,
  -x is south (the front door, stops 5 to 8). The 'x east, y north' in `gridmap.py` and the 'north
  up' on the charts from `nav_run.py` and `floor_map.py` are the floor camera's naming and are
  wrong by the compass; in the notes above 'west aisle' means the south side. The page draws the
  Drive map turned a quarter turn clockwise, south at the top (the monitor is on the south side),
  with a compass rose. The charts are not turned yet.
- **Outside** (2026-12-02): the yard door is in the north wall, shop y -0.56 to +0.47 (41 inches by
  lidar), with a green tarp 1.1 m beyond it. Outside is a concrete patio along the shop's outer
  wall, running west. The robot went out, 6 m west (to shop y = 6.0) and back; pictures
  [scratch/yard_view_4m.jpg](scratch/yard_view_4m.jpg), [scratch/yard_view_6m.jpg](scratch/yard_view_6m.jpg);
  a cabinet and the fence are about 2.5 m beyond that. East of the door there was no way through.
  For this: the door's cells were cleared in the count grid and the allowed area extended through
  it and over the patio (x 2.45 to 3.95 for y over 0.6; a 70 cm strip was too narrow once the
  pose had drifted); the frame's Y1 went from 3.2 to 12.8 (`gridmap.SHOP_Y1` is the old edge; the
  matcher fits only the shop); `Localizer.hold` (`POST /api/nav/fit {hold: true}`, not kept across
  a restart) carries the pose on odometry when the lidar fit goes poor, which it does 2 m from the
  door. Backups on vidar: `/var/lib/golem_grid/grid_20261202_doorclosed.npz`, `grid_20261202_small.npz`,
  `allowed_20261202_inside.npz`, `allowed_20261202_small.npz`. With the door shut the grid now has
  a hole where the door is. Nothing out there has been counted into the grid. The 32 inch door
  (a step outside it) has not been located in the grid: do not send the robot through any other
  opening.
- **Mapping the yard, later on 2026-12-02.** Fresh SLAM map started at stop 1, then out the door
  and 7 m west along the patio with a full turn at each stop, and back. SLAM's map is saved as
  [slam/maps/yard_20261202_slam.png](slam/maps/yard_20261202_slam.png) (+ `.json` with the tie to
  the shop frame). Findings:
  - SLAM and the shop localiser agree to 2.3 cm inside (45 paired poses), which ties SLAM's map to
    the shop frame far better than fitting walls (score 0.43).
  - Outside they part: at the far end SLAM had the robot at shop (2.02, 9.70), raw odometry at
    (2.41, 8.03), the shop localiser on 'hold' at (3.39, 7.13). The localiser's nudges against
    the near-empty grid outside made it worse than odometry alone. The camera at the far end
    (1.3 m from the end) agrees with SLAM.
  - Wheel encoders against the OTOS, distance: 1.05 inside, 1.61 outside; turning agrees to 1 %.
    Encoders over-read when wheels slip, so this does not say how far the robot went; with SLAM
    and the camera it points to the OTOS under-reading on the wet concrete outside. Not proven:
    a taped distance outside would settle it.
  - So outside the navigator now follows SLAM: with `hold` on and a non-fitted anchor
    (`POST /api/grid/anchor {x, y, rot, count_from_x}`), wherever the lidar's fit to the shop grid
    is under 0.45 the pose is SLAM's through the anchor. Driven back from the far end that way:
    15.5 m in 105 s, no stalls, and the shop localiser took over at the door with no correction.
  - `count_from_x` (2.65) lets the grid count from SLAM poses outside the north wall only, leaving
    the shop's counts alone. Counting happens only while the robot stands still; little was counted.
  - The allowed area now also covers x 0.5 to 7.85 for y over 2.9 (the patio runs south past the
    shop's west end). `pis/tools/scan_log.py` records every sweep with odometry, SLAM and shop
    poses (`pis/scratch/data/yard_log1.npz`).
  - Wi-Fi with the robot outside: signal -59 to -61 dBm on all three Pis, but 0.2 to 1.1 s round
    trips and some loss; the Mac to the access point 0.5 ms. vidar sends about 400 kB/s over Wi-Fi
    (ROS traffic: DDS is not kept on the wired network), heimdall 145 kB/s (the page). The robot's
    own wired network: 0.2 ms. Driving does not depend on the Wi-Fi; the page and monitoring do.
- **20 lb of weight added** (Eric, 2026-12-02 afternoon). Same lap and settings as before (0.40
  m/s): wheels slipping 18 % of driven time against 42 %, 24 % against 51 % on the uneven patches.
  Then the drive node's top speed went to 0.60 m/s with the lidar guard at 0.42/0.70 m
  (`/etc/default/xdrive-base` on thor, not in the role yet). At 0.45 m/s: 84 s, the best lap
  yet, slip 15 %, no grip recoveries. At 0.50 m/s: blocked short of stop 1 at the end, slip 16 %.
  The battery collapsed during the 0.55 m/s lap (11.28 V to 9.0 V). `pis/tools/lap_loop.sh`.
- **Ceiling tags** (`pis/tools/ceiling_log.py`, `pis/tools/ceiling_survey.py`, result
  `pis/slam/ceiling_tags.json`): all 25h9, 155 mm, 2.62 m up (Eric). From sightings while the robot
  stood still: the ceiling camera is 0.44 to 0.46 m above the floor (from the tags' size, and
  from the fit), turned 272.5 degrees on the robot, not mirrored; a tag's sightings agree to
  1.5 cm rms. Tags 9, 10, 12, 13 placed so far (shop frame and site grid in the file).
- **Survey tools for outside**, written, not yet run: `pis/tools/wall_tags.py` (25h9 tags in the
  forward colour camera, posed from their 155 mm size with the camera's own calibration,
  `pis/slam/forwardcam_info.json`), `pis/tools/floor_log.py` (the floor camera's tags, lines and
  white dots, `floor_lines.find_dots`, with floor positions, while still), `pis/tools/slam_anchor.py`
  (ties a fresh SLAM map to the shop from paired poses, then switches on following SLAM outside).
- **Web page:** the Cameras tab is now one view (colour, depth over it, lidar dots:
  `/api/frame/combo.jpg`) and the map; the point cloud has its own tab and streams only while open.
- **Persistent point cloud** (Point cloud tab, `/api/cloud_persist.bin`): every half second the
  depth camera's points go into 4 cm cubes in the odometry frame, each cube keeping only its latest
  point and colour; cubes unseen for 3 minutes drop out; at most 150,000. Served packed (int16 mm,
  uint8 colour, 9 bytes a point) in base_link as the robot stands now.
- **Not done: the yard survey.** A fresh SLAM map tied to the shop by paired poses disagreed with the
  lidar localiser by 9 to 43 cm inside the shop (the morning's tie: 2.3 cm), so it was not used.
  On the way, two bugs of mine, fixed: (1) following SLAM (hold + anchor) applied inside the shop
  too, so with that bad tie the navigator drove off course; it now applies only out past the north
  wall (shop x > 2.55); (2) widening the frame to x = 8 m broke the whole-grid matcher's unwrap
  (it placed the robot at shop x = 9.0); it now unwraps on the shop's own edge (`SHOP_X1`).
  Ceiling camera: lens 41 cm above the floor, turned 270 degrees from forward (Eric).
- **Wheel slip in the drive node** (`control.TractionSeeker`, `--traction on|off`, `xd cmd
  traction_on|traction_off`). The two wheels of a diagonal pair roll along the same line. On warped
  floor the robot stands on one diagonal pair plus one wheel, so it can push only along the loaded
  pair's line: asked to go another way it crawls and goes sideways while the light pair spins
  (measured: under half the asked speed 28 % of the time, over 20 degrees off the asked direction
  a third of the time). The warp goes as sin 2(heading - h0), so a heading where all four bear is
  never more than 45 degrees away. When (fl + rr) - (fr + rl) of the wheels' excess speed is over
  300 counts/s and the robot makes under 60 % of the asked speed for 0.3 s, the node turns at
  0.7 rad/s in place of the commanded turn (flipping once if it gets worse) until grip returns,
  then holds 1.5 s; the navigator keeps that heading for the next 40 cm. Status: `traction`;
  log columns `trac`, `seek`. One lap each at 0.40 m/s: 108 s against 133 s, no-grip recoveries 2
  against 5, 8.3 cm rms off the path against 10.0; it turned for grip 12 times and never gave up.
- Height contours on the map come from the hub IMU's tilt (new columns `upx, upy, ...` in the drive
  node's tick log). **Not reliable yet**: the fitted heights changed a great deal between one run and
  three, and the tilt-based estimate of the warp did not match the wheels. The IMU's tilt reading
  also shifts with turn rate (about 12 mrad at 0.5 rad/s), which the fit has to take out.
- The drive node's tick log is now kept across one restart (`/var/tmp/xdrive_base.csv.prev`): a
  restart in the middle of a survey lost eleven stops. What restarted the service is not known
  (systemd logged a stop right after a `stuck` report).
- Fixed on the way: after a no-grip turn inside the last 25 cm before a goal the navigator span on
  the spot until it gave up. Once on 2026-12-02 a restarted sensor API received no camera frames
  for four laps (the navigator then says `one sensor only: lidar` and holds 0.15 m/s) while the
  camera was publishing at 14 Hz; restarting the API again cured it. Not reproduced: six restarts
  in a row afterwards all got frames. Cause unknown (the unit is killed with SIGKILL and Fast DDS
  uses shared memory on vidar, which is where to look). `lap_practice.sh` waits 40 s for depth and
  only then restarts the API.
- Doors: `pis/tools/scan_record.py` collects lidar hits out to 12 m
  ([scratch/doors_scan.png](scratch/doors_scan.png)). First reading, not measured: a surface about
  1.1 m beyond the east wall (the wide door, which may be used), and scattered far returns 2.5 to
  4.5 m beyond the south wall (the 32 inch door onto the walkway, opposite the yard door: never go out of it, there is a step; written 'west' at first, from the floor camera's axis names: there is no west door, Eric 2026-12-05).
  The robot has not been outside; the allowed area still ends at the walls.
- **Night yard survey (2026-12-02, evening, dark, then rain).** Explored the patio three times
  (`pis/tools/explore_map.py`, `map_loop.py`) with `survey_log.py` logging every tag and floor mark
  while still. Findings:
  - **Drive with velocity bursts outside, not `xdq goto`.** With 20 lb aboard on rough concrete a
    goto's slow final crawl does not turn the wheels (encoders 0, no motor sound); the drive node
    calls it stuck and turns 30 degrees to 'free' it, again and again, which also smeared SLAM.
    Timed `xdq vel` at 0.3 m/s and 0.9 rad/s moves it (`explore_map.vmove`); turns under 25 degrees
    are too short a burst to start, so it drives at an angle instead (X-drive). Quick shaking
    bursts freed it when wedged.
  - **SLAM bends the patio.** Tag sightings sit on the right walls of the raw SLAM map, but the map
    itself has a ~30 degree kink halfway along the patio (one run: 18 % short instead). A rigid fit
    of the map to the tags then rotates the walls off the zero line. Tie the map to Eric's marks
    locally (dots, tags), not with one rigid fit. Golden map of the marks: `pis/slam/datums_map.png`
    (`pis/tools/datums_map.py`).
  - **Dot tie** (`pis/tools/dot_tie.py`): robot placed by Eric with the floor camera on dot 3,
    facing tag 4: tag 4 seen 1.89 m from the centre, 1.82 m by tape (6 cm); heading 88 degrees.
    `pis/scratch/explore/ties.jsonl`.
  - Tags not in `datums.md`: **15** (on a grey cabinet, ~0.67 m up) and **18** (leaning board,
    'ID 18'), both outside.
  - At night the robot's own shadow hides the floor under the floor camera; the dot detector also
    takes white paint specks for dots. Low cabinet legs, a patio heater base and a trash can were
    missed by lidar and depth: the robot wedged on each.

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
  drivers on the same devices. To switch to it on vidar (the allowances below
  were for the camera's old USB 2 link, where depth never arrived without them;
  not yet tried without them on USB 3):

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
- No bridge yet for ROS topics that should reach off the robot (see Network).
- Navigation (slam_toolbox, nav2) on thor.

## Change log

- 2026-12-05 (night): **robot health and a shared login.** `golem_health` (beacons, `/health.json`,
  page banner); `aprilcam-bridge@0/1` disabled on vidar; `shared_login` (`student` + published key,
  wiki `/robots/x-drive/access`). See the sections above.
- 2026-12-03 (night): **photo-textured shop model.** `tools/cabinet_photos.py` plans one standpoint
  per cabinet face (open floor, line of sight, up to 65 deg off square; faces over 1.8 m split into
  panels), drives there, shoots the 3D camera's colour frame, and warps each face out of its own photo
  (pose + lens model; no stitching across cabinets, Eric). 24 of 37 inside faces textured
  (`scratch/cab1203`); the rest face gaps narrower than the robot. `tools/shop_model.py --viewer --tex DIR`
  puts them on the boxes in `viewer/shop.html` (design/viewer template: item `tex` quads, links
  `#face=<id>` and `#cam=x,y,z,tx,ty,tz`). Box tops are not seen from 10 cm up.
- 2026-12-03 (night): **floor and ceiling cameras back** (Eric plugged them in again; the
  ceiling camera may have moved: check its fit). `golem-tags`, `golem-ceiling` and the page panels restored.
- 2026-12-03 (late evening): **the Arducam is out too** (Eric: the 3D camera's colour picture is
  better). `golem-up` retired; heimdall runs no cameras now; photos come from the 3D camera
  (`/api/frame/color.jpg`). tag_camera.py keeps its new `--focus`, `--fps`, `--jpeg-every` options.
- 2026-12-03 (evening): **one upward camera replaces the floor and ceiling cameras** (Eric
  unplugged both). Arducam 12MP (USB 0c45:0280) on heimdall, looking up and forward, lens focused
  by hand (no focus control over USB). Service `golem-up` (tag_camera.py, 1280x720 MJPEG at 30 fps, about 16 frames a
  second through the reader; 4032x3040 ran 2 and 1920x1080 5, too slow to focus by; no tag
  search, `--focus`), served at `http://golem.home/up/` (frame.jpg 1280 wide, full.jpg every 2 s,
  focus.jpg = the middle at 1:1, tags.json `sharpness`); on the page's Cameras tab
  (`http://golem.home/#cams`; tabs open from the URL now). `golem-tags` and `golem-ceiling` are
  retired (role var `golem_web_tag_cameras_retired`), so `/tags/` and `/ceiling/` are gone: the
  floor-cross and ceiling-tag tools have no camera. The camera's USB link is flaky at stream
  start (VIDIOC_STREAMON: Protocol error, about half the tries; heimdall has logged
  under-voltage since boot, throttled=0x50000); once streaming it holds.
- 2026-12-03: vidar's depth camera is on **USB 3** (5000 Mb/s, driver log
  "usb connect type: USB3.0"), since Eric changed the cable adapter on
  2026-12-02. It runs colour 1280x720@30 MJPG and depth at 30 fps, infrared
  still off (host_vars/vidar.yml). The USB 2 notes in older entries below are
  history. Also on 2026-12-03: vidar's card was checked on the Mac (read-only
  e2fsck: only orphan-inode and free-count leftovers from a power cut;
  badblocks: 0 bad blocks over the whole 128 GB). The lidar and camera were
  unplugged while the card was out and came back when replugged.
  Then out to **tag 4** in daylight: `slam_anchor.py 1.0 0.0 1.9 0.0` (12 pairs, 2.3 cm rms),
  navigator goto (3.1, 0) -> (3.2, 3) -> (3.2, 6) -> (3.1, 8.6) at 0.3 m/s, following SLAM
  outside; a few no-grip recoveries near y = 6 and at the goal, no stalls. From SLAM's
  (3.00, 8.62) facing 109 degrees, `wall_tags.py` saw tag 4 at 1.18 m, 0.57 m up, putting it at
  shop (2.38, 9.75) against the tape's (2.50, 10.64): SLAM's pose was about 0.9 m short along
  the patio (about 10 %), the same way as on 2026-12-02. Sightings in
  `pis/scratch/explore/tag4_20261203.jsonl`.
- 2026-12-03 (afternoon, Claude alone): **lessons, crosses, site map.**
  - `pis/LESSONS.md`: a playbook distilled from all the archived sessions; read it before a run.
  - Eric replaced the yard dots with spray-painted **white crosses**. The floor reader on
    heimdall (`golem_web/tag_camera.py`) no longer runs the dot finder: it runs
    `floor_lines.find_crosses` (two painted bars at right angles, found from the paint's profile
    across each direction on the floor) and reports `crosses` in `tags.json`. Mac side:
    `tools/cross_find.py`; walkers and loggers `tools/line_walk.py`, `tools/cross_log.py`.
  - sensor_api (vidar): outside, the navigator follows SLAM through the anchor whatever the
    lidar fit score (it had required under 0.45 and drifted 0.45 m); `/api/nav/fit` with
    `x, y, rot` sets the pose directly.
  - Out to the patio again, all three crosses found and logged, tags 3, 4, 15, 18 posed; back in
    through the yard door with the guard off for one burst (restored). `tools/site_map.py` fits
    the yard SLAM map to the taped marks (SLAM 7.7 % short, residuals 7 to 14 cm) and draws shop
    and yard together with every tag and mark: `pis/slam/site_map.png`. Results in
    `slam/datums.md`.
  - Indoor tours with full turns: tags 6 and 7 posed (18 cm and 12 cm off the tape). The garage
    lights were off for most of the first tour (the forward camera coped, the ceiling camera saw
    nothing); with them on, a second tour for the ceiling tags.
  - Ceiling tags re-surveyed with the logs of 12-02 and 12-03 together: all seven (8 to 14) in
    `slam/ceiling_tags.json`, 9 cm rms; tags 8, 11, 14 for the first time.
  - Second yard pass (fresh SLAM, re-anchored 2.7 cm rms): crosses found again within 13 to 35 cm
    of the first pass; SLAM 12 % short this time, again mostly between crosses 1 and 2.
  - Chalk line measured standing on it, both ways (`tools/chalk_fit.py`): y -0.771, 0.6 cm from
    the tape. The floor reader read a stain as a cross indoors: crosses now need 70 % of the
    paint in their two bars (deployed to heimdall; backup `floor_lines.py.bak1503`).
  - To-scale copy for drawing in OmniGraffle: `slam/site_map_quarter_inch.png` (`site_map.py
    --scale-in-per-ft 0.25`): 1/4 in = 1 ft, 100 px per foot, 400 dpi stored in the PNG, feet grid
    from tag 2, the garage drawing's sizes dimensioned on it.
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
