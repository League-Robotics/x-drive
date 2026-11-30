#!/usr/bin/env python3
"""Run each REV hub motor port in turn at positive power, to see which wheel
is on which port and which way it turns. Runs ON the Pi that owns the hub,
with revhub.service stopped (pis/wheel_test.sh does both).

Prints one line per event on stdout; the wrapper speaks them on the Mac:
  PORT <n>      the motor on port n has just started
  PAUSE         between passes
  ENC <n> <d>   encoder counts port n moved during its run (sign = direction)
"""
import argparse
import time

import rhsp
import serial

p = argparse.ArgumentParser()
p.add_argument('--ports', default='0,1,2,3')
p.add_argument('--signs', default='1,1,1,1',
               help='per port 0..3: -1 reverses that motor (as xdrive_wheel_signs)')
p.add_argument('--power', type=int, default=12000, help='rhsp duty units, 32767 = full')
p.add_argument('--on', type=float, default=1.5, help='seconds each motor runs')
p.add_argument('--gap', type=float, default=1.0, help='seconds between motors')
p.add_argument('--pause', type=float, default=3.0, help='seconds between passes')
p.add_argument('--passes', type=int, default=2)
a = p.parse_args()
ports = [int(s) for s in a.ports.split(',')]
signs = [int(s) for s in a.signs.split(',')]

port = rhsp.enumerate_hubs()[0]
s = serial.Serial(port, 460800, timeout=0.2)
s.reset_input_buffer(); s.reset_output_buffer(); s.close()
hub = rhsp.connect(port, timeout=0.15)
hub.start_keepalive(interval=0.5)
hub.init_peripherals()
for ch in range(4):
    hub.motors[ch].reset_encoder()
    hub.motors[ch].set_mode(rhsp.MotorMode.CONSTANT_POWER)
    hub.motors[ch].set_power(0)
    hub.motors[ch].enable()
print(f'BATTERY {hub.battery_voltage_mv()}', flush=True)


def enc(ch):
    return int(getattr(hub.bulk_input(), f'motor{ch}_encoder'))


try:
    for n in range(a.passes):
        for ch in ports:
            e0 = enc(ch)
            print(f'PORT {ch}', flush=True)
            hub.motors[ch].set_power(signs[ch] * a.power)
            time.sleep(a.on)
            hub.motors[ch].set_power(0)
            time.sleep(0.3)
            print(f'ENC {ch} {enc(ch) - e0}', flush=True)
            time.sleep(a.gap)
        print('PAUSE', flush=True)
        time.sleep(a.pause)
finally:
    for ch in range(4):
        try:
            hub.motors[ch].set_power(0)
        except Exception:
            pass
    hub.__exit__(None, None, None)
print('DONE', flush=True)
