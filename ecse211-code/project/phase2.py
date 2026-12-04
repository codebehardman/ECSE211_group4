#!/usr/bin/env python3
"""
ECSE 211 Phase 2 for the rebuilt robot (first version): drive through the street mapped by phase11.py
with the paddle wheel spinning.

    python3 phase2.py [map.json] [paddle_speed]      default phase11_map.json, 700 deg/s

Place the robot like for the mapping: axle on the entrance line, centred, facing into the street.
It reads the street pieces from the map, starts the paddle (motor C), and drives each piece to its known
length with the same right-wall following and grid-line corrections as the mapping. At each corner it
stops at the turn start and does the same corner turn (no bump needed); after the last piece it stops
with the axle on the exit line. The paddle stops at the end, on Ctrl+C / pkill, and on any error
(reset_brick in finally). Every reading goes to phase2_log.csv.
"""

import json
import signal
import sys
import time
from utils.brick import (Motor, EV3UltrasonicSensor, TouchSensor, EV3ColorSensor, NXTColorSensor,
                         reset_brick, BrickPi3)
import turret_map11 as tm

PADDLE_PORT = "C"
PADDLE_SPEED = 700            # deg/s (positive direction; which way collects is not confirmed)
T = tm.TILE


def on_sigterm(signum, frame):
    raise KeyboardInterrupt


def drive_piece(ref, half, target, stop_at, first):
    """Follow the right wall from ref to stop_at (axle, this piece's frame). If the wall ends first (the
    opening of a right corner, or the exit), drive straight the rest. Returns the position reached."""
    kind, p, where = tm.follow_wall(ref, half, target, first, stop_at=stop_at)
    if kind == "reached":
        return p
    if kind in ("bump", "bump-right"):
        raise tm.Unexpected("bumped into something at %.1f cm (nose), before the planned stop at %.1f"
                            % (where[0] if isinstance(where, tuple) else where, stop_at + tm.TOUCH_AHEAD))
    rest = stop_at - p
    tm.log("straight", p, "", "wall gone, straight %.1f cm to %.1f" % (rest, stop_at))
    if rest > 0.5 and tm.wheels(rest, rest, tm.SLOW_SPEED, watch_touch=True):
        raise tm.Unexpected("bumped into something driving straight to %.1f" % stop_at)
    return stop_at


def main():
    path = sys.argv[1] if len(sys.argv) > 1 else "phase11_map.json"
    try:
        speed = float(sys.argv[2]) if len(sys.argv) > 2 else PADDLE_SPEED
        with open(path) as f:
            segs = json.load(f)["segments"]
    except (OSError, ValueError, KeyError) as e:
        print(f"Can't read the map {path}: {e}. No motors started.")
        return 2
    if not segs or segs[-1]["turn"] != "end" or any(s["turn"] not in ("left", "right") for s in segs[:-1]):
        print(f"The map in {path} isn't a finished street (pieces: {segs}). No motors started.")
        return 2
    if not 50 <= speed <= 700:
        print("paddle speed must be 50-700 deg/s. No motors started.")
        return 2
    print("Route: " + ", ".join(f"{s['tiles']} tiles then {s['turn']}" for s in segs), flush=True)

    signal.signal(signal.SIGTERM, on_sigterm)
    tm.left_motor = Motor(tm.LEFT_MOTOR_PORT)
    tm.right_motor = Motor(tm.RIGHT_MOTOR_PORT)
    paddle = Motor(PADDLE_PORT)
    tm.us = EV3UltrasonicSensor(tm.US_SENSOR_PORT)
    tm.touch = TouchSensor(tm.TOUCH_SENSOR_PORT)
    tm.light_left = EV3ColorSensor(tm.LIGHT_LEFT_PORT, mode="red")
    tm.light_right = NXTColorSensor(tm.LIGHT_RIGHT_PORT)
    tm.light_right.brick.set_sensor_type(tm.light_right.port, BrickPi3.SENSOR_TYPE.NXT_COLOR_RED)
    tm.log_file = open("phase2_log.csv", "w")
    tm.log_file.write("time,phase,pos_cm,reading_cm,note\n")
    try:
        tw = time.time()
        while (tm.us.get_cm() is None or tm.touch.get_value() is None
               or None in tm.light_values()) and time.time() - tw < 6:
            time.sleep(0.1)
        if None in tm.light_values():
            tm.light_left = tm.light_right = None
            print("A light sensor isn't answering: driving without grid lines.", flush=True)
        if tm.touched():
            print("Touch sensor is pressed before starting. No motors started.", flush=True)
            return 0
        start = tm.us_median(7)
        if start is not None and tm.TARGET_RANGE[0] <= start <= tm.TARGET_RANGE[1]:
            target = (start + tm.CENTRED) / 2
        else:
            target = tm.CENTRED
        print(f"Start: right wall {start} cm, holding {target:.1f}", flush=True)
        tm.t_start = time.time()
        tm.log("start", 0, start, "target %.1f" % target)
        paddle.set_dps(speed)
        print(f"Paddle on at {speed:g} deg/s", flush=True)

        ref, half, first = 0.0, False, None
        for i, s in enumerate(segs, 1):
            goal = s["tiles"] * T                     # corner middle / exit line, in this piece's frame
            tm.half_frame[0] = half
            if s["turn"] == "end":
                drive_piece(ref, half, target, goal, first)
                print(f"{i}. {s['tiles']} tiles to the exit: done", flush=True)
                break
            d = 1 if s["turn"] == "left" else -1
            drive_piece(ref, half, target, goal - tm.CORNER[d]["stop"], first)
            print(f"{i}. {s['tiles']} tiles, turning {s['turn']}", flush=True)
            lost = tm.corner_turn(d, target)
            ref, half = tm.corner_end(d)[0] - lost, True
            first = tm.us_median(5)
            tm.log("after-turn", 0, first, "")
        print(f"Phase 2 route finished in {time.time() - tm.t_start:.1f} s", flush=True)
    except tm.Timeout:
        print(f"Time limit ({tm.TIME_LIMIT} s) reached. Stopped.", flush=True)
    except tm.Stuck as e:
        print(f"STUCK: {e}. Stopped.", flush=True)
    except tm.Unexpected as e:
        print(f"STOPPED: {e}", flush=True)
    except KeyboardInterrupt:
        print("Stopped.", flush=True)
    finally:
        try:
            paddle.set_dps(0)
            tm.set_speeds(0, 0)
        finally:
            reset_brick()
            tm.log_file.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
