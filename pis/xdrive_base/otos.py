"""SparkFun OTOS (optical tracking odometry sensor) read through a REV hub's
I2C port. Pure device code: no ROS.

The hub's I2C is slow from the host side (each register read is three serial
exchanges, about 8 ms), and hub firmware 1.7.2 answers a status query with
protocol NACK 41 while the bus is busy, so every exchange is retried through
that (same finding as revhub/bno055.py).

Units out of this module: metres, radians, seconds. Heading is counter-
clockwise positive. Position and velocity are the SENSOR's, in the frame it
had when tracking was last reset (mounting offset register kept at zero; the
mounting is applied in base_node.py).
"""
import math
import struct
import time

import rhsp

ADDR = 0x17
PRODUCT_ID = 0x5F
REG_PRODUCT, REG_SCALAR_LIN, REG_IMU_CAL, REG_RESET = 0x00, 0x04, 0x06, 0x07
REG_SIGNAL, REG_OFFSET, REG_STATUS, REG_POS = 0x0E, 0x10, 0x1F, 0x20
M_PER_LSB = 10.0 / 32768
RAD_PER_LSB = math.pi / 32768
MPS_PER_LSB = 5.0 / 32768
RPS_PER_LSB = math.radians(2000.0) / 32768


class HubI2C:
    """One I2C device on a hub port."""

    def __init__(self, hub, bus, addr):
        self.ses, self.dest, self.bus, self.addr = hub.session, hub.address, bus, addr
        self.busy, self.slow = 0, []         # counters for diagnosis; the caller may reset them

    def _tx(self, fn, *args):
        for _ in range(100):
            t0 = time.monotonic()
            try:
                return fn(self.dest, self.bus, *args)
            except rhsp.errors.NackError as exc:
                if 'NACK 41' not in str(exc):
                    raise
                self.busy += 1                   # the hub's I2C was still working on the last request
            finally:
                dt = time.monotonic() - t0
                if dt > 0.04:                    # the hub did not answer at once: the library retried
                    self.slow.append((getattr(fn, '__name__', '?'), round(dt * 1000)))
        raise RuntimeError('hub I2C bus stayed busy')

    def _done(self, query):
        st, data = self._tx(query)
        if st != 0:
            raise RuntimeError(f'hub I2C status {st}')
        return data

    def write(self, reg, data):
        self._tx(self.ses.i2c_write_multiple_bytes, self.addr, bytes([reg]) + bytes(data))
        self._done(self.ses.i2c_write_status_query)

    def read(self, reg, n):
        self._tx(self.ses.i2c_write_single_byte, self.addr, reg)
        self._tx(self.ses.i2c_read_multiple_bytes, self.addr, max(n, 2))
        return self._done(self.ses.i2c_read_status_query)


class OTOS:
    def __init__(self, hub, bus=0, linear_scalar=0, angular_scalar=0, signal=None):
        self.dev = HubI2C(hub, bus, ADDR)
        self.scalars = (int(linear_scalar), int(angular_scalar))
        self.signal = signal          # signal process config: bit 0 lookup table, 1 accelerometer,
                                      # 2 rotation, 3 variance; None leaves the chip's (0x0f)

    def begin(self):
        """Check the chip, write scalars (0.1 % a step, lost at power-off), zero
        the mounting offset. Does not calibrate or reset tracking."""
        if self.dev.read(REG_PRODUCT, 2)[0] != PRODUCT_ID:
            raise RuntimeError('no OTOS at 0x17')
        self.dev.write(REG_SCALAR_LIN, struct.pack('<bb', *self.scalars))
        self.dev.write(REG_OFFSET, bytes(6))
        if self.signal is not None:
            self.dev.write(REG_SIGNAL, bytes([self.signal]))

    def heading(self):
        return struct.unpack('<h', self.dev.read(REG_POS + 4, 2))[0] * RAD_PER_LSB

    def calibrate_gyro(self, max_drift=math.radians(0.03), tries=5):
        """Gyro bias calibration. The robot must be dead still: the drift is
        measured for a second afterwards and the calibration repeated if it
        is not near zero. Returns the last drift, rad/s."""
        drift = float('inf')
        for _ in range(tries):
            self.dev.write(REG_IMU_CAL, b'\xff')         # 255 samples, about 0.6 s
            t0 = time.monotonic()
            while self.dev.read(REG_IMU_CAL, 2)[0] and time.monotonic() - t0 < 3:
                time.sleep(0.05)
            h0, t0 = self.heading(), time.monotonic()
            time.sleep(1.0)
            d = (self.heading() - h0 + math.pi) % (2 * math.pi) - math.pi
            drift = d / (time.monotonic() - t0)
            if abs(drift) < max_drift:
                break
        return drift

    def reset_tracking(self):
        self.dev.write(REG_RESET, b'\x01')
        time.sleep(0.05)
        self.dev.write(REG_POS, bytes(6))

    def status(self):
        """Bits: 0 tilt warning, 1 optical tracking warning, 6 optical fatal, 7 IMU fatal."""
        return self.dev.read(REG_STATUS, 2)[0]

    def sample(self):
        """(x, y, heading, vx, vy, turn rate) of the sensor."""
        x, y, h, vx, vy, vh = struct.unpack('<6h', self.dev.read(REG_POS, 12))
        return (x * M_PER_LSB, y * M_PER_LSB, h * RAD_PER_LSB,
                vx * MPS_PER_LSB, vy * MPS_PER_LSB, vh * RPS_PER_LSB)
