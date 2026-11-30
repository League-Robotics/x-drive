#!/usr/bin/env python3
"""Update a REV Expansion Hub's firmware from Linux, over its USB port.

The hub's USB adapter is an FTDI FT230X whose CBUS0 is the hub's nRESET and
CBUS1 its nPROG (both active low). Resetting with nPROG held low starts the
hub's serial bootloader (TI Stellaris/Tiva protocol), which takes the image
in 8-byte packets, each acknowledged and status-checked. Procedure and
constants are from the FTC SDK (LynxUsbDeviceImpl, FlashLoaderManager and
its commands) and REV's node-expansion-hub-ftdi.

    sudo python3 hub_flash.py --probe             enter the bootloader, ping it, leave: writes nothing
    sudo python3 hub_flash.py --flash IMAGE.bin   write the image (give --sha256 to check the file first)

Stop everything that uses the hub first (xdrive-base). The kernel's ftdi_sio
driver exposes the CBUS pins as GPIO chip "ftdi-cbus" when the adapter's
EEPROM has them as GPIO (REV hubs do). A failed write can be repeated: the
bootloader is entered by the pins, not by the firmware.
"""
import argparse
import hashlib
import os
import sys
import time

import serial

ACK, NAK = 0xCC, 0x33
PING, DOWNLOAD, GET_STATUS, SEND_DATA, RESET = 0x20, 0x21, 0x23, 0x24, 0x25
SUCCESS = 0x40
QUANTUM = 8
GPIO = '/sys/class/gpio'


def cbus_base():
    for c in os.listdir(GPIO):
        if c.startswith('gpiochip') and open(f'{GPIO}/{c}/label').read().strip() == 'ftdi-cbus':
            return int(open(f'{GPIO}/{c}/base').read())
    sys.exit('no ftdi-cbus GPIO chip: is the hub plugged in, and are its CBUS pins GPIO?')


class Pins:
    """nRESET = CBUS0, nPROG = CBUS1."""

    def __init__(self):
        b = cbus_base()
        self.n = {'reset': b, 'prog': b + 1}
        for g in self.n.values():
            if not os.path.exists(f'{GPIO}/gpio{g}'):
                open(f'{GPIO}/export', 'w').write(str(g))
        for g in self.n.values():
            open(f'{GPIO}/gpio{g}/direction', 'w').write('high')     # output, not asserted

    def set(self, reset, prog, wait=0.075):
        open(f'{GPIO}/gpio{self.n["prog"]}/value', 'w').write('1' if prog else '0')
        open(f'{GPIO}/gpio{self.n["reset"]}/value', 'w').write('1' if reset else '0')
        time.sleep(wait)

    def enter_bootloader(self):
        self.set(1, 1); self.set(1, 0); self.set(0, 0); self.set(1, 0); self.set(1, 1)
        time.sleep(0.3)

    def reset_hub(self):
        self.set(1, 1); self.set(0, 1); self.set(1, 1)
        time.sleep(0.2)

    def release(self):
        for g in self.n.values():
            try:
                open(f'{GPIO}/gpio{g}/direction', 'w').write('in')
                open(f'{GPIO}/unexport', 'w').write(str(g))
            except OSError:
                pass


class Loader:
    def __init__(self, port):
        self.s = serial.Serial(port, 460800, timeout=1.0)

    def byte(self):
        """Next byte that is not 0x00 filler."""
        end = time.monotonic() + 1.0
        while time.monotonic() < end:
            b = self.s.read(1)
            if b and b[0] != 0:
                return b[0]
        raise TimeoutError('no answer from the bootloader')

    def autobaud(self):
        for _ in range(5):
            self.s.reset_input_buffer()
            self.s.write(b'\x55\x55'); self.s.flush()
            try:
                if self.byte() == ACK:
                    return
            except TimeoutError:
                pass
            time.sleep(0.04)
        raise RuntimeError('bootloader did not acknowledge the baud-rate bytes')

    def send(self, payload, want_ack=True):
        pkt = bytes([len(payload) + 2, sum(payload) & 0xFF]) + bytes(payload)
        for _ in range(3):
            self.s.write(pkt); self.s.flush()
            if not want_ack:
                return
            try:
                if self.byte() == ACK:
                    return
            except TimeoutError:
                pass
            time.sleep(0.04)
        raise RuntimeError(f'command 0x{payload[0]:02x} not acknowledged')

    def status(self):
        self.send([GET_STATUS])
        n = self.byte()
        rest = self.s.read(n - 1)
        if n != 3 or len(rest) != 2 or rest[0] != rest[1]:
            raise RuntimeError(f'bad status reply: {n} {rest.hex()}')
        self.s.write(bytes([ACK])); self.s.flush()
        return rest[1]

    def command(self, payload):
        for _ in range(2):
            self.send(payload)
            st = self.status()
            if st == SUCCESS:
                return
        raise RuntimeError(f'command 0x{payload[0]:02x} failed, status 0x{st:02x}')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--port', default='/dev/ttyUSB0')
    ap.add_argument('--probe', action='store_true')
    ap.add_argument('--flash', metavar='IMAGE')
    ap.add_argument('--sha256', help='refuse the image unless it has this SHA-256')
    a = ap.parse_args()
    if not (a.probe or a.flash):
        ap.error('--probe or --flash IMAGE')
    image = b''
    if a.flash:
        image = open(a.flash, 'rb').read()
        digest = hashlib.sha256(image).hexdigest()
        print(f'image {a.flash}: {len(image)} bytes, sha256 {digest}')
        if a.sha256 and digest != a.sha256.lower():
            sys.exit('checksum does not match: not flashing')
        if len(image) < 1024 or image[3] != 0x20:
            sys.exit('this does not look like a hub image (no RAM stack pointer at the start)')
        image += b'\xff' * (-len(image) % QUANTUM)
    try:
        open(f'/sys/bus/usb-serial/devices/{os.path.basename(a.port)}/latency_timer', 'w').write('1')
    except OSError:
        pass
    pins = Pins()
    try:
        pins.enter_bootloader()
        ld = Loader(a.port)
        ld.autobaud()
        ld.command([PING])
        print('bootloader answers (ping ok)')
        if a.flash:
            t0 = time.monotonic()
            ld.command([DOWNLOAD] + list((0).to_bytes(4, 'big')) + list(len(image).to_bytes(4, 'big')))
            for off in range(0, len(image), QUANTUM):
                ld.command([SEND_DATA] + list(image[off:off + QUANTUM]))
                if off % 8192 == 0:
                    print(f'  {off} / {len(image)}', flush=True)
            print(f'image written in {time.monotonic() - t0:.0f} s')
        ld.send([RESET], want_ack=False)
        time.sleep(0.1)
        ld.s.close()
    finally:
        pins.reset_hub()
        pins.release()
    print('hub reset to its firmware')


if __name__ == '__main__':
    main()
