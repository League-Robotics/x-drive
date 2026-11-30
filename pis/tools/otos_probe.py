#!/usr/bin/env python3
"""Look for the SparkFun OTOS (I2C 0x17) on the REV hub's I2C ports, and for
the hub's internal IMU (0x28). If the OTOS answers, print its versions and
status and log its pose for a few seconds. Motors are not run.
Runs ON the Pi with revhub.service stopped:
  ssh thor 'sudo systemctl stop motion-control revhub; sudo -u ros python3 -u - [secs]' < pis/tools/otos_probe.py
"""
import struct
import sys
import time

import rhsp
import serial

SECS = float(sys.argv[1]) if len(sys.argv) > 1 else 5.0
OTOS, BNO = 0x17, 0x28
port = rhsp.enumerate_hubs()[0]
s = serial.Serial(port, 460800, timeout=0.2)
s.reset_input_buffer(); s.reset_output_buffer(); s.close()
hub = rhsp.connect(port, timeout=0.15)
hub.start_keepalive(interval=0.5)
hub.init_peripherals()
print('hub:', port, hub.read_version_string())
ses, dest = hub.session, hub.address


# Same register access as imu_probe.py: poll through protocol NACK 41 (busy).
def _poll(query, bus):
    for _ in range(200):
        try:
            st, data = query(dest, bus)
        except rhsp.errors.NackError as exc:
            if 'NACK 41' in str(exc):
                continue
            raise
        if st == 0:
            return data
        raise RuntimeError(f'I2C status {st}')
    raise RuntimeError('I2C poll timeout')


def rd(bus, addr, reg, n):
    ses.i2c_write_single_byte(dest, bus, addr, reg)
    _poll(ses.i2c_write_status_query, bus)
    ses.i2c_read_multiple_bytes(dest, bus, addr, n)
    return _poll(ses.i2c_read_status_query, bus)


found = None
try:
    for bus in range(4):
        try:
            hub.i2c[bus].configure(min(int(e) for e in rhsp.enums.I2CSpeedCode))
        except Exception as exc:
            print(f'bus {bus}: configure failed: {exc!r}')
        for name, addr in (('OTOS 0x17', OTOS), ('IMU 0x28', BNO)):
            try:
                ids = rd(bus, addr, 0x00, 4)
                print(f'bus {bus}: {name}: ANSWERS, reg 0x00..0x03 = {ids.hex()}')
                if addr == OTOS and ids[0] == 0x5F and found is None:
                    found = bus
            except Exception as exc:
                print(f'bus {bus}: {name}: no answer ({exc})')

    if found is None:
        print('OTOS NOT FOUND on any bus (product id 0x5f at 0x17)')
        sys.exit(1)

    b = found
    ids = rd(b, OTOS, 0x00, 4)
    print(f'OTOS on bus {b}: product 0x{ids[0]:02x}, hardware v{ids[1] >> 4}.{ids[1] & 15}, firmware v{ids[2] >> 4}.{ids[2] & 15}')
    st = rd(b, OTOS, 0x1F, 2)[0]
    print(f'status 0x{st:02x}: tilt warn {st & 1}, optical tracking warn {st >> 1 & 1}, optical fatal {st >> 6 & 1}, IMU fatal {st >> 7 & 1}')
    cfg = rd(b, OTOS, 0x0E, 2)[0]
    print(f'signal process config 0x{cfg:02x} (lookup table, accel, rotation, variance = bits 0..3)')
    print(f'logging pose {SECS:.0f} s...')
    t0 = time.perf_counter(); n = 0; last = 0
    while time.perf_counter() - t0 < SECS:
        x, y, h, vx, vy, vh = struct.unpack('<6h', rd(b, OTOS, 0x20, 12))
        n += 1
        t = time.perf_counter() - t0
        if t - last >= 0.5:
            last = t
            print(f'  t {t:4.1f}  x {x * 10 / 32768:+.4f} m  y {y * 10 / 32768:+.4f} m  h {h * 180 / 32768:+.2f} deg'
                  f'   v {vx * 5 / 32768:+.3f} {vy * 5 / 32768:+.3f} m/s  {vh * 2000 / 32768:+.2f} dps')
    print(f'{n} reads = {n / SECS:.0f} Hz')
finally:
    hub.__exit__(None, None, None)
