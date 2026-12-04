#!/usr/bin/env python3
"""
Grid-line test for the rebuilt robot: drive straight, slowly, across a few grid lines and record where
each light sensor sees each line.

    python3 line_test.py [cm] [speed]          default 100 cm at 100 deg/s (wheels)
    python3 line_test.py correct [cm] [speed]  same, but steering by the lines: at each line the heading from the
                                               left/right timing (turret_map11.LineWatch, as in the mapping) replaces
                                               the wheel-encoder heading and the robot steers back to straight.
                                               Place it a few degrees crooked: later lines should read ~0 deg.

Place the robot square to the lines. Left light sensor S1 (EV3, reflected red), right light sensor
S2 (NXT, red LED). Prints, per line: where each sensor saw it (start, end, middle, darkest reading),
the left - right offset, and the spacing between lines. Every reading goes to line_test_log.csv.
Stops on the touch sensor, the stall stop, or Ctrl+C / pkill (reset_brick in finally).
"""

import math
import signal
import sys
import time
from utils.brick import Motor, EV3ColorSensor, NXTColorSensor, TouchSensor, reset_brick, BrickPi3
import turret_map11 as tm

LEFT_THRESHOLD = 17           # EV3 reflected red: floor ~21, line ~11-12 (its colour modes update too rarely
                              # while driving: they missed the lines)
RIGHT_THRESHOLD = 445         # NXT red LED raw: floor ~482, line ~409
KP_STRAIGHT = 2.0             # deg/s per wheel-degree of difference, keeps the wheels together
MIN_LINE_CM = 0.2             # a dark patch shorter than this is noise


def on_sigterm(signum, frame):
    raise KeyboardInterrupt


def ready(s, t=6.0):
    t0 = time.time()
    while s.get_status() != "VALID_DATA" and time.time() - t0 < t:
        time.sleep(0.05)


def left_value(sensor):
    v = sensor.get_value()
    return v if isinstance(v, (int, float)) else None


def find_lines(samples, threshold):
    """samples: (pos, value). Dark stretches -> list of (start, end, middle, darkest)."""
    lines, start, darkest = [], None, None
    for p, v in samples:
        if v is None:
            continue
        if v < threshold:
            if start is None:
                start, darkest = p, v
            darkest = min(darkest, v)
            end = p
        elif start is not None:
            if end - start >= MIN_LINE_CM:
                lines.append((start, end, (start + end) / 2, darkest))
            start = None
    if start is not None and end - start >= MIN_LINE_CM:
        lines.append((start, end, (start + end) / 2, darkest))
    return lines


KH_LINES = 3.0                # deg/s of steering per deg of heading (correct mode)


def main():
    args = sys.argv[1:]
    correct = bool(args) and args[0] == "correct"
    if correct:
        args = args[1:]
    try:
        dist = float(args[0]) if len(args) > 0 else 100.0
        speed = float(args[1]) if len(args) > 1 else 100.0
    except ValueError:
        print("usage: python3 line_test.py [cm] [speed]   (no motors started)")
        return 2
    if not (5 <= dist <= 200 and 40 <= speed <= 200):
        print("cm must be 5-200 and speed 40-200 deg/s. No motors started.")
        return 2
    signal.signal(signal.SIGTERM, on_sigterm)
    tm.left_motor = Motor(tm.LEFT_MOTOR_PORT)
    tm.right_motor = Motor(tm.RIGHT_MOTOR_PORT)
    left = EV3ColorSensor(1, mode="red")
    right = NXTColorSensor(2)
    right.brick.set_sensor_type(right.port, BrickPi3.SENSOR_TYPE.NXT_COLOR_RED)
    tm.touch = TouchSensor(tm.TOUCH_SENSOR_PORT)
    log = open("line_test_log.csv", "w")
    log.write("time,pos_cm,left_red,right_red\n")
    ls, rs = [], []
    events = []
    reason = "distance reached"
    try:
        ready(left)
        ready(right)
        time.sleep(0.3)
        print(f"Driving {dist:g} cm at {speed:g} deg/s{' steering by the lines' if correct else ''}. "
              f"Floor now: left {left_value(left)}, right {right.get_value()}", flush=True)
        tm.light_left, tm.light_right = left, right
        watch = tm.LineWatch()
        heading = 0.0                                  # deg, + = pointing left; wheel encoders between lines
        last = tm.encoders()
        tm.t_start = time.time()
        tm.TIME_LIMIT = dist / (speed * tm.CM_PER_DEG) * 2 + 10
        e0 = tm.encoders()
        stall = tm.StallWatch()
        t0 = time.time()
        while True:
            tm.check_time()
            l, r = tm.encoders()
            pos = ((l - e0[0]) + (r - e0[1])) / 2 * tm.CM_PER_DEG
            if pos >= dist:
                break
            if tm.touched():
                reason = "touch sensor pressed"
                break
            if correct:
                heading += math.degrees(((r - last[1]) - (l - last[0])) * tm.CM_PER_DEG / tm.TRACK)
                last = (l, r)
                ev = watch.update(pos)
                if ev is not None:
                    fix = tm.line_fix(ev[0], False)
                    events.append((ev[0] + tm.LIGHT_AHEAD, ev[1], heading, fix))
                    if ev[1] is not None and abs(ev[1]) <= tm.LINE_MAX_DEG:
                        heading = ev[1]
                corr = max(-15, min(15, KH_LINES * heading))   # pointing left -> steer right
            else:
                corr = KP_STRAIGHT * ((l - e0[0]) - (r - e0[1]))     # left ahead -> slow left
                corr = max(-15, min(15, corr))
            sp = min(speed, max(40, speed * (dist - pos) / 5 + 20))
            if correct:
                tm.set_speeds(sp + corr, sp - corr)            # + = turn right
            else:
                tm.set_speeds(sp - corr, sp + corr)
            stall.update(sp)
            lv = left_value(left)
            rv = right.get_value()
            if not isinstance(rv, (int, float)):
                rv = None
            ls.append((pos, lv))
            rs.append((pos, rv))
            log.write("%.3f,%.2f,%s,%s\n" % (time.time() - t0, pos, lv, rv))
            time.sleep(0.002)
        tm.stop(0.2)
        n = len(ls)
        dt = time.time() - t0
        print(f"Stopped ({reason}) after {pos:.1f} cm, {n} readings ({n / dt:.0f} per s, one every "
              f"{pos / max(n, 1) * 10:.1f} mm)", flush=True)
    except tm.Stuck as e:
        print(f"STUCK: {e}. Stopped.", flush=True)
    except tm.Timeout:
        print("Time limit. Stopped.", flush=True)
    except KeyboardInterrupt:
        print("Stopped.", flush=True)
    finally:
        try:
            tm.set_speeds(0, 0)
        finally:
            reset_brick()
            log.close()
    if correct:
        print("Lines while steering by them (heading from the line vs what the wheel encoders thought; distance "
              "error = how far the encoder distance drifted from the 30.48 cm line spacing since the first line):",
              flush=True)
        first = next((e[3] for e in events if e[3] is not None), None)
        for at, h, hw, fix in events:
            drift = "%+.1f cm" % (fix - first) if (fix is not None and first is not None) else "n/a"
            print("   line at %6.1f: heading %s (wheels said %+.1f), distance error %s"
                  % (at, "%+.1f deg" % h if h is not None else "n/a (one sensor)", hw, drift), flush=True)
    L = find_lines(ls, LEFT_THRESHOLD)
    R = find_lines(rs, RIGHT_THRESHOLD)
    for name, lines, floor in (("LEFT ", L, [v for _, v in ls if v is not None]),
                               ("RIGHT", R, [v for _, v in rs if v is not None])):
        fl = sorted(floor)[len(floor) // 2] if floor else None
        print(f"{name} sensor: floor median {fl}, {len(lines)} line(s):", flush=True)
        for i, (a, b, m, d) in enumerate(lines):
            gap = "" if i == 0 else f", {m - lines[i - 1][2]:.1f} cm after the previous"
            print(f"   line at {m:6.1f} cm (dark from {a:.1f} to {b:.1f}, {b - a:.1f} cm wide, darkest {d}){gap}",
                  flush=True)
    if L and R:
        print("Left - right (cm, + = left sees the line later):", flush=True)
        for m in [x[2] for x in L]:
            near = min(R, key=lambda x: abs(x[2] - m))
            if abs(near[2] - m) < 10:
                print(f"   line near {m:.1f}: {m - near[2]:+.2f}", flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
