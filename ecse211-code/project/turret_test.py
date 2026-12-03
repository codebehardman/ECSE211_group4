#!/usr/bin/env python3
"""
Turret test: turns ONLY the turret motor (port C) slowly to -90, 0, +90, 0 degrees
(encoder degrees from where it starts) and reads the ultrasonic at each stop.
No drive motors are created. Start with the sensor pointing straight ahead.
"""

import signal
import time
from utils.brick import Motor, EV3UltrasonicSensor, reset_brick

TURRET_PORT = "C"
US_PORT = 2
TURRET_SPEED = 60          # deg/s, slow
STEPS = (-90, 0, 90, 0)


def on_sigterm(signum, frame):
    raise KeyboardInterrupt


def read_us(us, n=7):
    vals = []
    for _ in range(n):
        v = us.get_cm()
        vals.append(255.0 if v is None or v <= 0 else v)
        time.sleep(0.05)
    return sorted(vals)[n // 2], vals


def main():
    signal.signal(signal.SIGTERM, on_sigterm)
    turret = Motor(TURRET_PORT)
    us = EV3UltrasonicSensor(US_PORT)
    t0 = time.time()
    while us.get_cm() is None and time.time() - t0 < 5:
        time.sleep(0.1)
    try:
        turret.set_dps(0)
        time.sleep(0.2)
        start = turret.get_encoder()
        print(f"turret encoder at start: {start}", flush=True)
        med, vals = read_us(us)
        print(f"start (0): ultrasonic {med} cm   {vals}", flush=True)
        for target in STEPS:
            turret.set_limits(dps=TURRET_SPEED)
            turret.set_position(start + target)
            t1 = time.time()
            while abs(turret.get_encoder() - (start + target)) > 2 and time.time() - t1 < 5:
                time.sleep(0.05)
            time.sleep(0.3)
            enc = turret.get_encoder() - start
            med, vals = read_us(us)
            print(f"turret {target:+4d} deg (encoder {enc:+d}): ultrasonic {med} cm   {vals}", flush=True)
    except KeyboardInterrupt:
        print("stopped", flush=True)
    finally:
        reset_brick()
        print("motors reset", flush=True)


if __name__ == "__main__":
    main()
