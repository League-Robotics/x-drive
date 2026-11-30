#!/usr/bin/env python3
"""Probe the REV hub's internal IMU: is it there, what is it, how fast can it
be read, how steady is the heading with the robot still. Motors are not run.
Runs ON the Pi with revhub.service stopped:
  ssh thor 'sudo systemctl stop motion-control revhub; sudo -u ros python3 -u -' < pis/tools/imu_probe.py
"""
import statistics
import struct
import sys
import time

import rhsp
import serial

SECS = float(sys.argv[1]) if len(sys.argv) > 1 else 10.0
port = rhsp.enumerate_hubs()[0]
s = serial.Serial(port, 460800, timeout=0.2)
s.reset_input_buffer(); s.reset_output_buffer(); s.close()
hub = rhsp.connect(port, timeout=0.15)
hub.start_keepalive(interval=0.5)
hub.init_peripherals()
print('version:', hub.read_version_string())
print('I2CSpeedCode:', {e.name: int(e) for e in rhsp.enums.I2CSpeedCode})


def timed(fn, n):
    ts = []
    for _ in range(n):
        t0 = time.perf_counter(); fn(); ts.append((time.perf_counter() - t0) * 1000)
    ts.sort()
    return f'median {statistics.median(ts):.2f} ms, p95 {ts[int(n*0.95)]:.2f} ms, max {ts[-1]:.2f} ms -> {1000/statistics.median(ts):.0f} Hz'


# rhsp's I2CDevice.read_register does not survive this hub's firmware (1.7.2):
# a status query while the bus is busy comes back as protocol NACK 41, not as
# a status byte. So: own register access that polls through NACK 41.
ses, dest, ADDR = hub.session, hub.address, 0x28
polls = [0, 0]


def _poll(query):
    for _ in range(200):
        polls[0] += 1
        try:
            st, data = query(dest, 0)
        except rhsp.errors.NackError as exc:
            if 'NACK 41' in str(exc):
                polls[1] += 1
                continue
            raise
        if st == 0:
            return data
        raise RuntimeError(f'I2C status {st}')
    raise RuntimeError('I2C poll timeout')


def wr(reg, data):
    ses.i2c_write_multiple_bytes(dest, 0, ADDR, bytes([reg]) + data)
    _poll(ses.i2c_write_status_query)


def rd(reg, n):
    ses.i2c_write_single_byte(dest, 0, ADDR, reg)
    _poll(ses.i2c_write_status_query)
    ses.i2c_read_multiple_bytes(dest, 0, ADDR, n)
    return _poll(ses.i2c_read_status_query)


def rd1(reg, n):
    """One-transaction register read (newer firmware command)."""
    ses.transaction('I2CWriteReadMultipleBytes', dest=dest, channel=0, address=ADDR,
                    startRegister=reg, numberOfBytes=n)
    return _poll(ses.i2c_read_status_query)


try:
    for code in sorted(int(e) for e in rhsp.enums.I2CSpeedCode):
        try:
            hub.i2c[0].configure(code)
        except Exception as exc:
            print('configure', code, 'failed:', exc); continue
        try:
            ids = rd(0x00, 4)
        except Exception as exc:
            print(f'speed {code}: no answer at 0x28 on bus 0: {exc!r}'); continue
        print(f'speed {code}: 0x28 reg 0x00..0x03 = {ids.hex()} (BNO055 = a0fb320f)')
        if ids[0] != 0xA0:
            continue
        wr(0x3D, b'\x00'); time.sleep(0.03)      # CONFIG
        wr(0x3B, b'\x00')                         # units: deg, dps
        wr(0x3D, b'\x08'); time.sleep(0.1)       # IMU (accel+gyro fusion, no magnetometer)
        print('  opr_mode', rd(0x3D, 2)[:1].hex(), 'calib', rd(0x35, 2)[:1].hex(), 'sys_status', rd(0x39, 2).hex())
        polls[:] = [0, 0]
        print('  I2C read euler 6 bytes :', timed(lambda: rd(0x1A, 6), 200))
        print('  I2C read gyro+euler 12 :', timed(lambda: rd(0x14, 12), 200), 'polls/busy', polls)
        try:
            print('  one-transaction read 12:', timed(lambda: rd1(0x14, 12), 200), rd1(0x00, 4).hex())
            rd = rd1
        except Exception as exc:
            print('  one-transaction read not available:', repr(exc))

    print('bulk_input alone         :', timed(hub.bulk_input, 200))
    def both():
        hub.bulk_input(); rd(0x14, 12)
    print('bulk_input + IMU read    :', timed(both, 200))

    # Hub-side block polling into the bulk packet (may be a no-op on this firmware).
    try:
        imu = rhsp.sensors.imu.IMU(hub.session, hub.address)
        time.sleep(0.2)
        b = hub.bulk_input()
        print('IMUBlockReadConfig: imu_block', b.imu_block.hex(), 'status', b.imu_status)
    except Exception as exc:
        print('IMUBlockReadConfig failed:', repr(exc))

    # Still-robot heading: noise, drift, and how often the value really changes.
    print(f'logging {SECS:.0f} s, robot still...')
    t0 = time.perf_counter(); rows = []
    while time.perf_counter() - t0 < SECS:
        raw = rd(0x14, 12)
        gx, gy, gz, h, r, p = struct.unpack('<6h', raw)
        rows.append((time.perf_counter() - t0, h / 16, r / 16, p / 16, gz / 16))
    hs = [x[1] for x in rows]; gzs = [x[4] for x in rows]
    changes = sum(1 for a, b in zip(rows, rows[1:]) if a[1:] != b[1:])
    print(f'  {len(rows)} reads = {len(rows)/SECS:.0f} Hz; value changed on {changes} of them = {changes/SECS:.0f} Hz')
    print(f'  heading first {hs[0]:.3f} last {hs[-1]:.3f} min {min(hs):.3f} max {max(hs):.3f} deg')
    print(f'  roll {rows[-1][2]:.2f} pitch {rows[-1][3]:.2f} deg; gyro z mean {statistics.mean(gzs):.4f} sd {statistics.pstdev(gzs):.4f} dps')
    print('  calib', rd(0x35, 2)[:1].hex())
finally:
    hub.__exit__(None, None, None)
