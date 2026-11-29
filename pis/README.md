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
| `heimdall` | Pi 4 | Camera (IMX296 global shutter, CSI), lidar (RPLIDAR C1) | 192.168.4.155 | 10.77.0.155 |
| `thor` | Pi 4 | Motion control (REV Hub), navigation | 192.168.4.156 | 10.77.0.156 |
| `tyr` (held) | | Third Pi, if added | 192.168.4.157 | 10.77.0.157 |

Ubuntu 24.04, ROS 2 Kilted, `ROS_DOMAIN_ID` 42 (the garage fleet's domain).
Logins: `ansible` (key, NOPASSWD sudo), `jtl` (key), `ros` (after Ansible).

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
| `ansible/playbooks/site.yml` | Wired network, then the garage `site.yml`, then the robot-only roles |
| `ansible/roles/rplidar/` | Robot-only role: RPLIDAR driver, `/dev/rplidar`, service started on plug-in |

## Flash a card

```bash
./pis/flash.sh --detect                                  # find the card
./pis/flash.sh heimdall -d /dev/diskN --confirm /dev/diskN
```

The card boots with the hostname, the Wi-Fi address and the `ansible` account.
ROS is installed by Ansible, not put on the card. Label the card.

## Deploy

```bash
# once per session, in the home-network repo:
#   dotconfig key load ansible     decrypts config/files/ansible
#   dotconfig load main            writes .env (Wi-Fi and ros passwords)
./pis/play.sh playbooks/site.yml --limit heimdall
./pis/play.sh playbooks/rplidar.yml --limit heimdall     # one role
cd pis/ansible && ansible heimdall -m ping                # ad-hoc
```

`play.sh` is `ansible-playbook` with the two passwords read from the garage
`.env` (which does not `source` cleanly, 2026-11-29).

## Different from a garage Pi

- Wired network is the robot's own subnet (above), set with `wired_ip4` and
  `wired_prefix` in the inventory.
- No XFCE/VNC desktop (`configure_desktop: false`).
- `rplidar` role (not in the garage project).
- `thor` has baldur's X-drive calibration (baldur drove this robot before).
  Baldur and thor must not run at the same time: both use `/cmd_vel`.

## Not done yet

- Nothing here has run on a Pi. First run: watch the wired play, the fleet
  package collection (needs GitHub), and `rplidar_c1_launch.py`.
- A card boots with `eth0` on DHCP, which gets no answer on the switch; the
  wired play replaces it with the static address.
- DDS between the two Pis is not pinned to the wired network yet; only thor's
  drive services list heimdall's wired address as a peer.
- Navigation (slam_toolbox, nav2) on thor.

## Change log

- 2026-11-29: directory created. Names and addresses reserved in the
  home-network repo and on sajak (`heimdall.home`, `thor.home`, `tyr.home`).
  heimdall's card flashed by Eric (Ubuntu 24.04.5); first boot OK on Wi-Fi.
