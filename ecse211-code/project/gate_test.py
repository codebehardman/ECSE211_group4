#!/usr/bin/env python3
"""
Dump gate check: turns ONLY motor A (the gate) by a small angle, slowly, then stops. No other motor is created.

    python3 gate_test.py [deg] [back]     default +30 deg; "back" = return to the start after 3 s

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
STALL_TIME = 0.8              # s without moving -> blocked, stop


def on_sigterm(signum, frame):
    raise KeyboardInterrupt


def turn(motor, deg):
    """Turn by deg (signed) with simple speed control; returns the angle actually turned."""
    e0 = motor.get_encoder()
    target = e0 + deg
    s = 1 if deg > 0 else -1
    t_last, e_last = time.time(), e0
    while True:
        e = motor.get_encoder()
        rem = (target - e) * s
        if rem <= 1:
            break
        motor.set_dps(s * max(MIN_SPEED, min(SPEED, rem * 3)))
        if e != e_last:
            t_last, e_last = time.time(), e
        elif time.time() - t_last > STALL_TIME:
            print(f"  blocked: no movement for {STALL_TIME} s, stopping", flush=True)
            break
        time.sleep(0.01)
    motor.set_dps(0)
    time.sleep(0.3)
    return motor.get_encoder() - e0


def main():
    args = sys.argv[1:]
    back = "back" in args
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
