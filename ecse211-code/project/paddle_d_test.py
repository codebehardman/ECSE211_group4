#!/usr/bin/env python3
"""
Paddle motor check on the rebuilt robot: spins ONLY motor C (the paddle is on port C; D is now the right wheel)
at PADDLE_SPEED for up to RUN_TIME s, then stops by itself. No other motor is created.
Prints the encoder every second and the total change at the end (sign = direction).
Ctrl+C or `pkill -f paddle_d_test.py` stops it; reset_brick() always runs.

    python3 paddle_d_test.py [speed]     (deg/s, 50-600, default 300)
"""

import signal
import sys
import time
from utils.brick import Motor, reset_brick

PADDLE_PORT = "C"
PADDLE_SPEED = 300            # deg/s
RUN_TIME = 15.0               # s, max


def on_sigterm(signum, frame):
    raise KeyboardInterrupt


def main():
    speed = PADDLE_SPEED
    if len(sys.argv) > 1:
        try:
            speed = float(sys.argv[1])
        except ValueError:
            speed = -1
        if not 50 <= speed <= 600:
            print("speed must be 50-600 deg/s. No motor started.")
            return
    signal.signal(signal.SIGTERM, on_sigterm)
    paddle = Motor(PADDLE_PORT)
    e0 = None
    reason = "time limit"
    t0 = time.time()
    try:
        e0 = paddle.get_encoder()
        print(f"motor {PADDLE_PORT} at {speed:g} deg/s for up to {RUN_TIME:g} s, start encoder {e0}", flush=True)
        paddle.set_dps(speed)
        next_log = 1.0
        while time.time() - t0 < RUN_TIME:
            if time.time() - t0 >= next_log:
                print(f"t={time.time() - t0:4.1f}s  encoder change {paddle.get_encoder() - e0:+d} deg", flush=True)
                next_log += 1.0
            time.sleep(0.05)
    except KeyboardInterrupt:
        reason = "stopped (Ctrl+C / pkill)"
    finally:
        try:
            paddle.set_dps(0)
        finally:
            time.sleep(0.3)
            try:
                if e0 is not None:
                    d = paddle.get_encoder() - e0
                    print(f"{reason} after {time.time() - t0:.1f} s: motor {PADDLE_PORT} encoder change {d:+d} deg "
                          f"({abs(d) / 360:.1f} turns, {'positive' if d > 0 else 'negative' if d < 0 else 'no'} direction)",
                          flush=True)
            finally:
                reset_brick()


if __name__ == "__main__":
    main()
