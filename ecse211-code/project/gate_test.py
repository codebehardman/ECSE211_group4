#!/usr/bin/env python3
"""
Dump gate check: turns ONLY motor A (the gate) by a small angle, slowly, then stops. No other motor is created.

    python3 gate_test.py [deg] [back]     default +30 deg; "back" = return to the start after 3 s
    python3 gate_test.py -30 shake [n] [closed=E] [endopen]
                                          fast: to the closed position (encoder E, default where it is now),
                                          then -30 and back n times (default 3); endopen = finish open.
                                          Every move goes to an exact encoder position (fast, then a slow finish).

Prints the encoder before and after (sign = direction). Gives up if the motor can't move (gate blocked)
instead of pushing. Ctrl+C / pkill stops it; reset_brick() always runs.
"""

import signal
import sys
import time
from utils.brick import Motor, reset_brick

GATE_PORT = "A"
SPEED = 90                    # deg/s
MIN_SPEED = 30                # deg/s near the end
FAST_SPEED = 500              # deg/s, shake
FAST_MIN = 120                # deg/s, shake: slowest near the end
STALL_TIME = 0.8              # s without moving -> blocked, stop


def on_sigterm(signum, frame):
    raise KeyboardInterrupt


def turn(motor, deg, speed=None, min_speed=None, gain=3):
    """Turn by deg (signed) with simple speed control; returns the angle actually turned."""
    speed = speed or SPEED
    min_speed = min_speed or MIN_SPEED
    e0 = motor.get_encoder()
    target = e0 + deg
    s = 1 if deg > 0 else -1
    t_last, e_last = time.time(), e0
    while True:
        e = motor.get_encoder()
        rem = (target - e) * s
        if rem <= 1:
            break
        motor.set_dps(s * max(min_speed, min(speed, rem * gain)))
        if e != e_last:
            t_last, e_last = time.time(), e
        elif time.time() - t_last > STALL_TIME:
            print(f"  blocked: no movement for {STALL_TIME} s, stopping", flush=True)
            break
        time.sleep(0.01)
    motor.set_dps(0)
    time.sleep(0.3)
    return motor.get_encoder() - e0


COAST = 15                    # deg: at FAST_SPEED the motor coasts ~15-17 deg after the stop command


def move_to(motor, target, fast=True):
    """Go to an absolute encoder position: fast until COAST deg before it, then a slow finish (either way)."""
    t_last, e_last = time.time(), motor.get_encoder()
    if fast:
        s = 1 if target > e_last else -1
        while (target - motor.get_encoder()) * s > COAST:
            motor.set_dps(s * FAST_SPEED)
            e = motor.get_encoder()
            if e != e_last:
                t_last, e_last = time.time(), e
            elif time.time() - t_last > STALL_TIME:
                print("  blocked, stopping", flush=True)
                break
            time.sleep(0.005)
        motor.set_dps(0)
        time.sleep(0.12)
    t0 = time.time()
    while time.time() - t0 < 3:
        err = target - motor.get_encoder()
        if abs(err) <= 1:
            break
        motor.set_dps((1 if err > 0 else -1) * max(40, min(150, abs(err) * 6)))
        time.sleep(0.005)
    motor.set_dps(0)
    time.sleep(0.05)
    return motor.get_encoder()


def main():
    args = sys.argv[1:]
    back = "back" in args
    shake = None
    closed = None
    endopen = "endopen" in args
    args = [a for a in args if a != "endopen"]
    for a in list(args):
        if a.startswith("closed="):
            closed = int(a.split("=", 1)[1])
            args.remove(a)
    if "shake" in args:
        i = args.index("shake")
        shake = int(args[i + 1]) if len(args) > i + 1 and args[i + 1].isdigit() else 3
        args = args[:i] + args[i + 2 if len(args) > i + 1 and args[i + 1].isdigit() else i + 1:]
        if not 1 <= shake <= 10:
            print("shake count must be 1-10. No motor started.")
            return 2
    args = [a for a in args if a != "back"]
    try:
        deg = float(args[0]) if args else 30.0
    except ValueError:
        print("usage: python3 gate_test.py [deg] [back]   (no motor started)")
        return 2
    if not 1 <= abs(deg) <= 180:
        print("deg must be 1-180 (either sign). No motor started.")
        return 2
    signal.signal(signal.SIGTERM, on_sigterm)
    gate = Motor(GATE_PORT)
    try:
        e0 = gate.get_encoder()
        print(f"motor {GATE_PORT}: start encoder {e0}, turning {deg:+g} deg at {SPEED} deg/s", flush=True)
        if shake:
            c = e0 if closed is None else closed
            o = c + int(deg)
            print(f"  closed = {c}, open = {o}: going to closed first", flush=True)
            print(f"  at {move_to(gate, c, fast=False)}", flush=True)
            for k in range(1, shake + 1):
                a = move_to(gate, o)
                time.sleep(0.3)
                b = move_to(gate, c)
                print(f"  {k}: open at {a}, closed at {b}", flush=True)
                time.sleep(0.3)
            if endopen:
                print(f"  final open at {move_to(gate, o)}", flush=True)
            print(f"done, encoder {gate.get_encoder()}", flush=True)
            return 0
        done = turn(gate, deg)
        print(f"  turned {done:+d} deg (encoder now {gate.get_encoder()})", flush=True)
        if back:
            time.sleep(3)
            print("  turning back", flush=True)
            done2 = turn(gate, -done)
            print(f"  turned {done2:+d} deg back (encoder now {gate.get_encoder()}, start was {e0})", flush=True)
    except KeyboardInterrupt:
        print("Stopped.", flush=True)
    finally:
        try:
            gate.set_dps(0)
        finally:
            reset_brick()
    return 0


if __name__ == "__main__":
    sys.exit(main())
