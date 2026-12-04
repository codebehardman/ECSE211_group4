#!/usr/bin/env python3
"""
ECSE 211 Phase 2 for the rebuilt robot: drive through a mapped street with the paddle wheel spinning.

    python3 phase2.py [map.json] [paddle_speed]
        robot placed at the entrance; drive the street with the paddle on, stop on the exit line.
    python3 phase2.py map.json paddle_speed origin s1x s1y s2x s2y d1x d1y d2x d2y
        e.g. python3 phase2.py street_snow_test.json 700 origin 1 2 1 1 2 -1 3 -1
        full run: start at the origin (axle on (0, 0), facing +y, dump gate CLOSED) -> drive to the entrance
        -> collect (paddle on in the street) -> leave the street -> drive to the drop-off -> back up to it
        (back of the robot 1 cm from the d1-d2 line, facing +y) -> dump (gate -30 / +55, three times, then
        closed) -> back to the origin (facing +y).

Street driving: each piece of the map to its known length with the same right-wall following and grid-line
corrections as the mapping; at each corner the same corner turn (no bump needed). Open floor: the same planner
and drives as phase11 (origin mode). The drop-off must be on the bottom edge of the map (y = -1), facing +y.
Paddle and gate stop at the end, on Ctrl+C / pkill and on any error (reset_brick in finally).
Every reading goes to phase2_log.csv.
"""

import json
import math
import signal
import sys
import time
from utils.brick import (Motor, EV3UltrasonicSensor, TouchSensor, EV3ColorSensor, NXTColorSensor,
                         reset_brick, BrickPi3)
import turret_map11 as tm
import phase11 as p11
import gate_test as gate_lib

PADDLE_PORT = "C"
PADDLE_SPEED = 700            # deg/s (positive direction)
GATE_PORT = "A"
GATE_OPEN = -30               # deg from closed (opens)
GATE_SWING = 55               # deg back from open (swings 25 past closed, shakes the snow out)
DUMP_TIMES = 3
TIME_LIMIT_FULL = 420         # s, whole run from the origin
T = tm.TILE
DIRS = p11.DIRS

# Parking at the drop-off: turn from facing -x to facing +y in the one-tile corridor along the bottom edge
# (boxes above, board edge below) in small right spins, backing up between them so the front-right corner
# stays under the boxes. Around 50 deg one wheel is ~2-3 cm past the board edge (someone catches it).
PARK_STEP = 5.0               # deg per spin step
PARK_MARGIN = 1.0             # cm kept below the boxes (the y = 0 line) by the front corners
PARK_BACK_GAP = 1.0           # cm from the back of the robot to the d1-d2 line at the end
PARK_MEASURE_BACK = 20.0      # cm to back up to get the ultrasonic under a box when it sees none at the turn start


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


def drive_street(segs, target):
    ref, half, first = 0.0, False, None
    for i, s in enumerate(segs, 1):
        goal = s["tiles"] * T                     # corner middle / exit line, in this piece's frame
        tm.half_frame[0] = half
        if s["turn"] == "end":
            drive_piece(ref, half, target, goal, first)
            print(f"{i}. {s['tiles']} tiles to the exit: done", flush=True)
            return
        d = 1 if s["turn"] == "left" else -1
        drive_piece(ref, half, target, goal - tm.CORNER[d]["stop"], first)
        print(f"{i}. {s['tiles']} tiles, turning {s['turn']}", flush=True)
        lost = tm.corner_turn(d, target)
        ref, half = tm.corner_end(d)[0] - lost, True
        first = tm.us_median(5)
        tm.log("after-turn", 0, first, "")


def street_points(segs):
    """Entrance, corner middles, exit in the street's own frame (cm), and the exit direction index."""
    pts, h, p = [(0.0, 0.0)], 0, (0.0, 0.0)
    for s in segs:
        dx, dy = DIRS[h]
        p = (p[0] + dx * s["tiles"] * T, p[1] + dy * s["tiles"] * T)
        pts.append(p)
        if s["turn"] == "left":
            h = (h + 1) % 4
        elif s["turn"] == "right":
            h = (h - 1) % 4
    return pts, h


# ---------- parking at the drop-off ----------

def park_plan(a0):
    """From facing -x with the axle at height a0 (cm, negative: below the y = 0 line of the boxes):
    [(heading_deg, back_cm)] before each PARK_STEP right spin, the axle height at 90 deg, and the +x shift
    the backing adds."""
    a, x, th, moves = a0, 0.0, 0.0, []
    while th < 90 - 1e-6:
        need = min(-PARK_MARGIN - (tm.BODY_FRONT * math.sin(math.radians(t)) +
                                   tm.BODY_HALF * math.cos(math.radians(t)))
                   for t in [th + k * 0.5 for k in range(int(PARK_STEP / 0.5) + 1)])
        d = 0.0
        if a > need and th > 0:
            d = (a - need) / math.sin(math.radians(th))
            a -= d * math.sin(math.radians(th))
            x += d * math.cos(math.radians(th))
        moves.append((th, d))
        th += PARK_STEP
    return moves, a, x


def spin_step(deg):
    """Spin deg (+ left); on a touch: stopped, back off 2 cm, then finish the rest of the spin."""
    e0 = tm.encoders()
    if tm.spin(deg):
        l, r = tm.encoders()
        done = math.degrees(((r - e0[1]) - (l - e0[0])) / 2 * tm.CM_PER_DEG / (tm.SPIN_TRACK / 2))
        print("  touch while turning at the drop-off: backing off 2 cm", flush=True)
        tm.log("park-touch", done, "", "touch during a %.1f deg spin step after %.1f" % (deg, done))
        tm.wheels(-2.0, -2.0, tm.BACK_SPEED)
        if abs(deg - done) > 0.5:
            tm.spin(deg - done)


def move_along(d):
    """Signed straight move (+ forward) without grid lines."""
    if d > 0.3:
        tm.wheels(d, d, tm.SLOW_SPEED, watch_touch=True)
    elif d < -0.3:
        tm.wheels(d, d, tm.BACK_SPEED)


def park(x_now, drop_x):
    """From facing -x in the bottom-row corridor at x_now: turn to facing +y with the back PARK_BACK_GAP above
    the board edge, centred on drop_x. Returns what unpark needs to drive the same way out."""
    d = tm.us_median(7)                               # sensor points right = +y, at the box above
    if d is None or not 2 <= d <= 15:                 # sensor not under a box here: back up until it is
        tm.wheels(-PARK_MEASURE_BACK, -PARK_MEASURE_BACK, tm.BACK_SPEED)
        x_now += PARK_MEASURE_BACK
        d2 = tm.us_median(7)
        tm.log("park", 0, d2, "first reading %s (no box above): backed %.0f cm and measured again"
               % (d, PARK_MEASURE_BACK))
        d = d2
    a0 = -(d + tm.US_RIGHT) if d is not None and 2 <= d <= 15 else -T / 2
    moves, a90, shift = park_plan(a0)
    start_x = drop_x - shift
    go = x_now - start_x                              # facing -x: forward = towards smaller x
    tm.log("park", 0, d, "axle %.1f below the boxes; %+.1f cm to the turn start; %d steps" % (-a0, go, len(moves)))
    print(f"Drop-off: box above reads {d} cm; {go:+.1f} cm to the turn start, then {len(moves)} turn steps",
          flush=True)
    if go > 0.3:
        tm.drive_straight(go, False)
    else:
        move_along(go)
    for th, back in moves:
        tm.check_time()
        if back > 0.05:
            tm.wheels(-back, -back, tm.BACK_SPEED)
        spin_step(-PARK_STEP)
        tm.log("park", th + PARK_STEP, "", "backed %.1f, now %.0f deg" % (back, th + PARK_STEP))
    a_end = p11.MAP_Y[0] * T + PARK_BACK_GAP + tm.BODY_BACK
    move_along(a_end - a90)                           # facing +y: + = forward
    tm.log("park", 90, "", "parked: axle %.1f, back %.1f cm from the edge" % (a_end, PARK_BACK_GAP))
    return moves, a90, a_end, start_x, a0


def unpark(moves, a90, a_end):
    """The parking moves in reverse: ends facing -x where the parking turn started."""
    move_along(a90 - a_end)
    for th, back in reversed(moves):
        tm.check_time()
        spin_step(PARK_STEP)
        if back > 0.05:
            tm.wheels(back, back, tm.SLOW_SPEED, watch_touch=True)


def dump(gate, closed):
    print(f"Dumping: gate {GATE_OPEN:+d} then {GATE_OPEN + GATE_SWING:+d} from closed, {DUMP_TIMES} times",
          flush=True)
    for k in range(DUMP_TIMES):
        a = gate_lib.move_to(gate, closed + GATE_OPEN)
        time.sleep(0.3)
        b = gate_lib.move_to(gate, closed + GATE_OPEN + GATE_SWING)
        time.sleep(0.3)
        tm.log("dump", k + 1, "", "open at %d, swung to %d (closed %d)" % (a, b, closed))
    c = gate_lib.move_to(gate, closed)
    tm.log("dump", 0, "", "gate closed at %d" % c)


# ---------- main ----------

def main():
    a = sys.argv[1:]
    path = a[0] if a else "phase11_map.json"
    full = "origin" in a
    try:
        speed = float(a[1]) if len(a) > 1 and a[1] != "origin" else PADDLE_SPEED
        with open(path) as f:
            segs = json.load(f)["segments"]
        if full:
            v = [float(x) for x in a[a.index("origin") + 1:]]
            if len(v) != 8:
                raise ValueError("origin needs s1x s1y s2x s2y d1x d1y d2x d2y")
            s1, s2, d1, d2 = (v[0], v[1]), (v[2], v[3]), (v[4], v[5]), (v[6], v[7])
    except (OSError, ValueError, KeyError, IndexError) as e:
        print(f"Can't start: {e}. No motors started.")
        return 2
    if not segs or segs[-1]["turn"] != "end" or any(s["turn"] not in ("left", "right") for s in segs[:-1]):
        print(f"The map in {path} isn't a finished street (pieces: {segs}). No motors started.")
        return 2
    if not 50 <= speed <= 700:
        print("paddle speed must be 50-700 deg/s. No motors started.")
        return 2
    print("Route: " + ", ".join(f"{s['tiles']} tiles then {s['turn']}" for s in segs), flush=True)

    if full:
        entrance, h0 = p11.entrance_from(s1, s2)
        if entrance is None:
            print("s1 and s2 must be neighbouring grid points. No motors started.")
            return 2
        if not (d1[1] == d2[1] == p11.MAP_Y[0] and abs(d1[0] - d2[0]) == 1):
            print("This version only parks at a drop-off on the bottom edge (y = -1), d1 and d2 one tile apart. "
                  "No motors started.")
            return 2
        pts, k = street_points(segs)
        gpts = [p11.to_grid(p, entrance, h0) for p in pts]
        tiles = p11.street_tiles(gpts)
        h_out = (h0 + k) % 4
        exit_ = gpts[-1]
        boxes = p11.wall_boxes(set(tiles), entrance, h0, exit_, h_out)
        drop_x = (d1[0] + d2[0]) / 2 * T
        node_x = int(round((drop_x - park_plan(-T / 2)[2]) / p11.H))   # turn start, a node in the bottom row
        drop_goal = {(node_x, -1, 2)}
        approach = p11.approach_plan(entrance, h0)
        print(f"Entrance {p11.pt(entrance)} going {p11.DIR_NAME[h0]}, exit {p11.pt(exit_)} going "
              f"{p11.DIR_NAME[h_out]}, drop-off {p11.pt((drop_x, d1[1] * T))}", flush=True)

    signal.signal(signal.SIGTERM, on_sigterm)
    tm.left_motor = Motor(tm.LEFT_MOTOR_PORT)
    tm.right_motor = Motor(tm.RIGHT_MOTOR_PORT)
    paddle = Motor(PADDLE_PORT)
    gate = Motor(GATE_PORT) if full else None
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
        closed = gate.get_encoder() if full else None
        tm.t_start = time.time()
        if full:
            tm.TIME_LIMIT = TIME_LIMIT_FULL
            for turn, nh, d, st in approach:
                if turn:
                    tm.spin(turn)
                tm.drive_straight(d, abs(st - round(st)) > 0.25, tm.OPEN_SPEED)
            print(f"At the entrance ({time.time() - tm.t_start:.1f} s)", flush=True)

        paddle.set_dps(speed)
        print(f"Paddle on at {speed:g} deg/s", flush=True)
        found, points, status = tm.map_street(expected=segs)    # same driving as the mapping, map as a check
        paddle.set_dps(0)
        print(f"Street done ({status}, {time.time() - tm.t_start:.1f} s), paddle off", flush=True)
        same = [(f["tiles"], f["turn"]) for f in found] == [(s["tiles"], s["turn"]) for s in segs]
        print("Street as driven: " + ", ".join(f"{f['tiles']} {f['turn']}" for f in found) +
              (" (same as the map)" if same else "  -- NOT the same as the map"), flush=True)
        tm.log("street", 0, "", "driven %s, map %s" % ([(f["tiles"], f["turn"]) for f in found],
                                                       [(s["tiles"], s["turn"]) for s in segs]))
        if status != "end":
            print("The street wasn't finished: stopping here.", flush=True)
            return 0
        a_, b_ = points[-2], points[-1]                # back onto the exit line
        back = tm.ahead_end[0] - math.hypot(b_[0] - a_[0], b_[1] - a_[1])
        if back > 0.3:
            tm.wheels(-back, -back, tm.BACK_SPEED)
        if not full:
            return 0
        if not same:
            print("Driven street differs from the map: not planning the open-floor trips on it. Stopped.",
                  flush=True)
            return 0

        pose = [exit_[0], exit_[1], h_out]
        if not p11.drive_home(pose, boxes, drop_goal, "the drop-off"):
            return 0
        x_node = node_x * p11.H
        moves_p, a90, a_end, start_x, a0 = park(x_node, drop_x)
        print(f"Parked at the drop-off ({time.time() - tm.t_start:.1f} s)", flush=True)
        dump(gate, closed)
        print(f"Dumped ({time.time() - tm.t_start:.1f} s), leaving the drop-off", flush=True)
        unpark(moves_p, a90, a_end)
        move_along(start_x - x_node)                  # facing -x: back onto the bottom-row node
        home = p11.drive_home([x_node, -T / 2, 2], boxes)
        print(("Back at the origin" if home else "Not back at the origin") +
              f" ({time.time() - tm.t_start:.1f} s in total)", flush=True)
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
            if gate is not None:
                gate.set_dps(0)
            tm.set_speeds(0, 0)
        finally:
            reset_brick()
            tm.log_file.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
