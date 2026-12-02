#!/usr/bin/env python3
"""
Paddle wheel + drive test.

    python3 paddle_drive_test.py collect   # drive forward slowly, paddle sweeps snow in (max 30 s)
    python3 paddle_drive_test.py dump      # robot stays still, paddle pushes snow out (max 15 s)

Stops by itself after the time limit. Ctrl+C or `pkill -f paddle_drive_test.py`
also stop it cleanly (reset_brick() always runs).
"""

import signal
import sys
import time
from utils.brick import Motor, reset_brick


# ============================ SETTINGS ============================

LEFT_MOTOR_PORT = "A"
RIGHT_MOTOR_PORT = "D"
PADDLE_MOTOR_PORT = "B"     # from paddle_wheel_test.py
MOTOR_DIRECTION = -1        # drive motors are mounted flipped: -1 makes positive speeds drive forward

DRIVE_SPEED = 100           # deg/s, forward, "collect" only
PADDLE_SPEED = 150          # deg/s (300 was too fast on the first collect run)
PADDLE_DIRECTION = -1       # +1 or -1: which way is "collect". FLIP THIS if the paddle sweeps outward.
                            # (-1 = same direction paddle_wheel_test.py used)

COLLECT_TIME = 30           # s, max
DUMP_TIME = 15              # s, max
LOG_EVERY = 1.0             # s

# ==================================================================


def on_sigterm(signum, frame):
    # pkill sends SIGTERM; turn it into an exception so the finally block runs
    raise KeyboardInterrupt


def main():
    if len(sys.argv) != 2 or sys.argv[1] not in ("collect", "dump"):
        print("usage: python3 paddle_drive_test.py collect|dump   (no motors started)")
        return 2
    mode = sys.argv[1]
    signal.signal(signal.SIGTERM, on_sigterm)

    left = Motor(LEFT_MOTOR_PORT)
    right = Motor(RIGHT_MOTOR_PORT)
    paddle = Motor(PADDLE_MOTOR_PORT)

    if mode == "collect":
        drive = DRIVE_SPEED
        paddle_dps = PADDLE_DIRECTION * PADDLE_SPEED
        limit = COLLECT_TIME
    else:
        drive = 0                                   # dump: the robot must not move
        paddle_dps = -PADDLE_DIRECTION * PADDLE_SPEED
        limit = DUMP_TIME

    print(f"{time.strftime('%H:%M:%S')} mode={mode} drive={drive} deg/s (x MOTOR_DIRECTION {MOTOR_DIRECTION}) "
          f"paddle={paddle_dps} deg/s on port {PADDLE_MOTOR_PORT} "
          f"(PADDLE_DIRECTION={PADDLE_DIRECTION}) max {limit} s", flush=True)

    t0 = time.time()
    reason = "time limit"
    e0 = (0, 0, 0)
    try:
        e0 = (left.get_encoder(), right.get_encoder(), paddle.get_encoder())
        left.set_dps(MOTOR_DIRECTION * drive)
        right.set_dps(MOTOR_DIRECTION * drive)
        paddle.set_dps(paddle_dps)
        next_log = 0.0
        while True:
            t = time.time() - t0
            if t >= limit:
                break
            if t >= next_log:
                e = (left.get_encoder(), right.get_encoder(), paddle.get_encoder())
                print(f"t={t:5.1f}s  encoders since start: left A {e[0] - e0[0]:+6d}  right D {e[1] - e0[1]:+6d}  "
                      f"paddle B {e[2] - e0[2]:+6d}", flush=True)
                next_log += LOG_EVERY
            time.sleep(0.05)
    except KeyboardInterrupt:
        reason = "stopped (Ctrl+C / pkill)"
    except Exception as err:
        reason = f"ERROR {type(err).__name__}: {err}"
        raise
    finally:
        try:
            left.set_dps(0)
            right.set_dps(0)
            paddle.set_dps(0)
        finally:
            reset_brick()
        try:
            e = (left.get_encoder(), right.get_encoder(), paddle.get_encoder())
            totals = (f"left A {e[0] - e0[0]:+d}, right D {e[1] - e0[1]:+d}, "
                      f"paddle B {e[2] - e0[2]:+d} deg")
        except Exception:
            totals = "encoders unavailable"
        print(f"{time.strftime('%H:%M:%S')} done after {time.time() - t0:.1f} s: {reason}. "
              f"Totals: {totals}. Motors reset.", flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
