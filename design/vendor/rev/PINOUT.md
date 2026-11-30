# REV Expansion Hub (REV-31-1153): ports and pinouts

Collected 2026-11-29 from REV's and FIRST's docs (links at the end).

![REV hub pinout](hub_pinout.png)

The diagram is REV's, drawn for the Control Hub. REV publishes no separate one
for the Expansion Hub and says its IO ports are "identical in specification to
the Control Hub". Pin order below is read off that diagram and matches the wire
colours REV states in text. It has NOT been checked on our hub with a meter:
before wiring anything that is not a REV cable, confirm which end pin is GND
(continuity to the XT30 negative).

The hub is a 3.3 V logic device. Only the analog inputs accept 5 V.

## Pin order

Order is as drawn in the diagram, GND end first. REV cable wire colours in brackets.

| Port | Connector | Pins |
|---|---|---|
| Battery (2) | XT30 | +, - (marked on the case). Male contacts by convention power in, female power out to a second hub. |
| Motor 0-3 | JST VH 2-pin, 3.96 mm | M+ (red), M- (black) |
| Encoder 0-3 | JST PH 4-pin, 2.0 mm | GND (black), 3.3V (red), Ch A (white), Ch B (blue) |
| I2C 0-3 | JST PH 4-pin | GND (black), 3.3V (red), SDA (white), SCL (blue) |
| Digital 0-1, 2-3, 4-5, 6-7 | JST PH 4-pin | GND (black), 3.3V (red), n+1 odd channel (white), n even channel (blue) |
| Analog 0-1, 2-3 | JST PH 4-pin | GND (black), 3.3V (red), n+1 odd channel (white), n even channel (blue) |
| RS485 (2) | JST PH 3-pin | GND, B, A |
| UART (2) | JST PH 3-pin | GND, RX, TX. Debug only; baud and level not published. |
| Servo 0-5 | 0.1" header, 3-pin | GND, 5V, signal. Not keyed: it can go in backwards. |
| +5V power (2) | 0.1" header, 3-pin | GND, 5V, GND |
| Mini USB | USB Mini-B | To the host (our Pi, `rhsp` at 460800 baud). |

Note that the encoder port's pin order (Ch B at the far end from GND) is the
same GND, 3.3V, white, blue order as the sensor ports.

## Limits

| Port | Signal | Supply | Supply current |
|---|---|---|---|
| Battery | 8 to 15 V, 12 V nominal; 15 V absolute max | | |
| Motor | | battery | 10 A continuous, 20 A absolute max per port (self protects on heat; battery fuse is the real limit) |
| Encoder | 0 to 3.3 V | 3.3 V | 500 mA total over the four ports |
| Digital | 0 to 3.3 V, pull-up on every input | 3.3 V | 1 A total |
| Analog | 0 to 5 V | 3.3 V | 500 mA total |
| I2C | 0 to 3.3 V, 100 / 400 kHz, 2.49 k pull-ups | 3.3 V | 500 mA total |
| Servo | 0 to 5 V, pulse 500 to 2500 us | 5 V | 2 A per pair (0-1, 2-3, 4-5) |
| +5V power | | 5 V | 2 A over both ports |
| Servo and +5V together | | | 5 A absolute max |

JST PH contacts: 2 A, 32 to 24 AWG. JST VH: 10 A at 16 AWG, 22 to 16 AWG.

## Hooking things up

- **Motors with encoders**: motor lead to Motor n, encoder lead to the Encoder
  port beside it (same number). Ch A leads Ch B with positive voltage on M+
  for REV HD Hex and Core Hex motors. A 5 V encoder needs the level shifter.
- **Stand-alone encoders** (odometry pods) go on any Encoder port, 3.3 V.
- **I2C**: each port is its own bus, so two devices with the same address go on
  different ports. REV makes no splitter for two devices on one port. Pull-ups
  are in the hub's spec; 3.3 V devices (Qwiic, e.g. the OTOS) connect directly:
  the Qwiic pin order is GND, 3.3V, SDA, SCL, the same as the hub's, but Qwiic
  is JST SH 1.0 mm, so it needs a PH-to-SH cable.
- **I2C port 0** carries the internal IMU at 0x28 on hubs that have one (BNO055
  on Expansion Hubs shipped before December 2021; later ones have no IMU).
  Prefer ports 1 to 3 for external devices. Our hub has the BNO055 (answers
  `a0fb320f` at 0x28 on port 0, 2026-11-29).
- **OTOS**: on I2C port 0 since 2026-11-29, sharing the bus with the IMU (0x17
  and 0x28 do not clash). `pis/tools/otos_probe.py` finds it: product 0x5f,
  hardware v1.1, firmware v1.0, pose read at 95 Hz. So Eric's adapter cable
  is wired right as plugged in; still not checked with a meter.
- **Digital**: one connector is two channels. A simple switch goes between a
  signal pin and GND (inputs are pulled up, so closed reads low). A single
  channel REV sensor such as the Touch Sensor uses the n+1 (odd, white) channel.
- **Analog**: 0 to 5 V in, but the power pin is 3.3 V. A 5 V analog sensor needs
  its 5 V from somewhere else (the +5V power header) with a common ground.
- **5 V digital or I2C devices**: through REV's Logic Level Converter
  (REV-31-1389), never directly.
- **Servos**: standard hobby order GND, 5V, signal. Watch the 2 A per pair.
- **+5V power**: for a USB hub or similar; 2 A across both.
- **Second hub**: XT30 to XT30 for power, 3-pin JST PH between RS485 ports
  (either port on each; both for redundancy). Give each hub its own address
  before joining them (default address 2).
- **UART**: leave alone.

## OTOS adapter cable (hub I2C to Qwiic)

Colour chart: [otos_cable.html](otos_cable.html)
(http://127.0.0.1:8773/design/vendor/rev/otos_cable.html with the repo root served).

- Qwiic colours (SparkFun's standard): black GND, red 3.3V, blue SDA, yellow SCL.
- Eric's JST PH cable (photo `design/photos/Exhub-20261129-173558.jpg`, plugged
  into I2C 3): black, red, white, yellow from the label (outer) side of the socket.
- In that photo the socket's key notches match REV's drawing turned 180 degrees,
  which puts SCL at the label side and GND at the hub-centre side. So on Eric's
  cable, by the drawing: yellow GND, white 3.3V, red SDA, black SCL. NOT yet
  confirmed with a meter (ground is the end wire the other three read +3.3 V
  against). Record the result here when it is measured.

## Not found

- Which physical end of each socket is GND on the Expansion Hub's own case
  (only the Control Hub drawing exists).
- Digital pull-up value, UART baud and level, the main microcontroller.
- FIRST's wiring sheets are said to mark encoder ports 0 and 3 as hardware
  decoded (1 and 2 in software, so worse at high count rates). Seen only in a
  search summary, not read at the source.

## Sources

- https://docs.revrobotics.com/duo-control/control-system-overview/port-pinouts
- https://docs.revrobotics.com/duo-control/control-system-overview/expansion-hub-basics
- https://docs.revrobotics.com/duo-control/control-system-overview/integrated-sensors
- https://docs.revrobotics.com/duo-control/control-system-overview/cables-and-connectors
- https://docs.revrobotics.com/duo-control/sensors/encoders
- https://docs.revrobotics.com/duo-control/sensors/digital
- https://docs.revrobotics.com/duo-control/sensors/analog
- https://docs.revrobotics.com/duo-control/sensors/i2c
- https://docs.revrobotics.com/duo-control/sensors/5v-sensors
- https://ftc-docs.firstinspires.org/control_hard_compon/rc_components/hub/ports/exh-ports.html
- https://ftc-docs.firstinspires.org/hardware_and_software_configuration/configuring/configuring_dual_hubs/configuring-dual-hubs.html
