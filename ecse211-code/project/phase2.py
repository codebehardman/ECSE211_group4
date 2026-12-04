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
STRAIGHT_NEAR = 10.0          # cm: a touch this close to a planned turn start = at the corner, turn there

# Parking at the drop-off: turn from facing -x to facing +y in the one-tile corridor along the bottom edge
# (boxes above, board edge below) in small right spins, backing up between them so the front-right corner
# stays under the boxes. Around 50 deg one wheel is ~2-3 cm past the board edge (someone catches it).
PARK_STEP = 5.0               # deg per spin step
PARK_MARGIN = 1.0             # cm kept below the boxes (the y = 0 line) by the front corners
PARK_BACK_GAP = 2.0           # cm planned from the back of the robot to the d1-d2 line (0.0 went over the edge;
                              # with 1.0 it stopped ~2 cm
                              # short of the edge, so 0 plans 1 cm more backing (~1 cm gap on the board)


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
    tm.log("straight", p, "", "wall gone, straight %.1f cm to %.1f (steering by the grid lines)" % (rest, stop_at))
    for attempt in range(tm.SIDE_TOUCH_MAX + 1):
        if rest <= 0.5:
            break
        try:
            tm.drive_straight(rest, half, tm.SLOW_SPEED, stop_at - rest)   # steers straight; grid lines (on the
                                                                          # piece's own grid) fix the position
            break
        except tm.Unexpected as e:
            went = tm.last_drive[0]
            left = rest - went
            if left < STRAIGHT_NEAR:                    # at the corner anyway: off the wall, call it the turn start
                tm.wheels(-tm.TOUCH_BACKOFF, -tm.TOUCH_BACKOFF, tm.BACK_SPEED)
                tm.log("straight", stop_at - left, "", "touch %.1f cm before the turn start: taken as reached" % left)
                print(f"  touch {left:.1f} cm before the turn start: backing off, turning here", flush=True)
                return stop_at
            if attempt == tm.SIDE_TOUCH_MAX:
                raise
            tm.log("side-touch", stop_at - left, "", "%s: backing off %.0f, turning %.0f right"
                   % (e, tm.SIDE_BACK, tm.SIDE_TURN))
            print(f"  touch on the straight ({left:.1f} cm to go): backing off, turning away, carrying on", flush=True)
            tm.wheels(-tm.SIDE_BACK, -tm.SIDE_BACK, tm.BACK_SPEED)
            tm.spin(-tm.SIDE_TURN)
            rest = left + tm.SIDE_BACK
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
        # hold the piece TURN_OUTSIDE toward the outside of the coming corner (right turn: further from the right
        # wall; left turn: closer to it), so the turn clears the inside wall edge
        drive_piece(ref, half, target - d * tm.TURN_OUTSIDE, goal - tm.CORNER[d]["stop"], first)
        print(f"{i}. {s['tiles']} tiles, turning {s['turn']}", flush=True)
        lost = tm.corner_turn(d, target)
        ref, half = tm.corner_end(d)[0] - lost - tm.TURN_OUTSIDE, True   # started that far back along the new street
        first = tm.us_median(5)
        tm.log("after-turn", 0, first, "")
        moved, first = tm.sidestep_if_close(first, target)
        ref += moved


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
    d = tm.us_median(7)                               # logged only: a shifted box would mislead the parking
    a0 = -T / 2                                       # corridor centre (set by the corner turn into the row)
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
            for i, (turn, nh, d, st) in enumerate(approach):
                if turn:
                    tm.spin(turn)
                if i == len(approach) - 1:            # turned towards the street: paddle on for the drive in
                    paddle.set_dps(speed)
                    print(f"Paddle on at {speed:g} deg/s (facing the street)", flush=True)
                tm.drive_straight(d, abs(st - round(st)) > 0.25, tm.OPEN_SPEED)
            print(f"At the entrance ({time.time() - tm.t_start:.1f} s)", flush=True)

        if not full:
            paddle.set_dps(speed)
            print(f"Paddle on at {speed:g} deg/s", flush=True)
        start = tm.us_median(7)
        if start is not None and tm.TARGET_RANGE[0] <= start <= tm.TARGET_RANGE[1]:
            target = (start + tm.CENTRED) / 2
        else:
            target = tm.CENTRED
        print(f"Start: right wall {start} cm, holding {target:.1f}", flush=True)
        tm.log("start", 0, start, "target %.1f" % target)
        # the map gives every corner: stop at each turn start and turn in steps (no bump into the wall ahead);
        # wall following, grid lines, sidestep after a turn, touch / stall rules as in the mapping
        drive_street(segs, target)
        paddle.set_dps(0)
        print(f"Street done ({time.time() - tm.t_start:.1f} s), paddle off", flush=True)
        if not full:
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
