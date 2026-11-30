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

## OTOS and rotating in place

The SparkFun OTOS is on the hub's I2C port 0 (address 0x17), read through the
hub by thor. No ROS node reads it yet: `revhub.service` owns the hub's serial
line, so the tools below stop the drive services while they run.

| Tool | What |
|---|---|
| `tools/otos_probe.py` | Is the OTOS there; versions, status, pose for a few seconds. Wheels do not run |
| `spin_test.sh out.csv ...` | Runs `tools/spin_test.py` on thor: rotate and translate in steps, log OTOS, hub IMU and encoders, optionally hold the centre of rotation in place with the OTOS |
| `tools/spin_fit.py out.csv` | From that log: where the OTOS is relative to the centre of rotation, and how far the centre wandered (`uv run --with numpy`) |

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
- 8.2 encoder counts per degree of robot rotation; wheels track each other
  to 0.3 %.

```bash
./pis/spin_test.sh spin.csv --seq 400:38 --hold 3 --hold-ki 1.5 \
    --r 0.2051,0.0211 --minv=956,-962,-973,-1045 --otos-scalars=0,-7
uv run --with numpy pis/tools/spin_fit.py spin.csv
```

`--seq=-400:38` turns the other way (counter-clockwise from above).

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

## Looking at it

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

- Mounting positions (vidar host_vars) are part measured, part fitted:
  `base_link` is the robot's centre at floor level. Lidar: centre, zero angle
  to the rear (yaw 180; the fit said 176). Camera: 31 cm up, centred. Not
  measured: the lidar's height and the camera's distance ahead of centre
  (0.20 m, from matching depth data to the scan). The two sensors agree to a
  few cm with these, with a few degrees of rotation left over.
- The 3d-camera project's web app (Fusion view) opens the lidar and the camera
  itself, so it cannot run next to these ROS drivers on the same devices.
- heimdall's camera node stalled once while its services stayed "active"
  (2026-11-29); the garage watchdog did not restart it.
- heimdall showed under-voltage twice on 2026-11-29 (none in the hour after
  its power cycle) and froze when it compiled the lidar driver with four
  jobs. `/opt/rplidar_ws` and the udev rule are still on it, unused.
- DDS between the Pis is not pinned to the wired network yet; only thor's
  drive services list heimdall's wired address as a peer.
- Navigation (slam_toolbox, nav2) on thor.

## Change log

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
