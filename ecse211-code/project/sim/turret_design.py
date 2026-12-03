#!/usr/bin/env python3
"""
SIM ONLY (not robot code yet): Phase 1 street mapping with a rotating ultrasonic.

Robot starts at the street entrance (axle on the entrance line, facing in).
  1. Drive forward, sensor looking straight ahead. Each time the two light
     sensors cross a grid line: square up to the line, count a tile, glance
     left and right with the sensor (re-centre in the street if both walls are
     there; both sides open = the street ended at this line).
  2. Wall ahead at STOP_AHEAD: stop with the axle TURN_START_BEFORE cm before the
     middle of the corner tile, look left and right, turn toward the open side
     with the spin-then-arc manoeuvre (fits the 29 x 19 cm body in a 30.48 cm street).
  3. Map = whole tiles from the line count (lengths reported in cm, corner-middle to
     corner-middle, same format as street_map_command.py).
"""

import json
import math
import time
from utils.brick import Motor, EV3UltrasonicSensor, NXTColorSensor, wait_ready_sensors, reset_brick

# ============================ SETTINGS ============================

LEFT_MOTOR_PORT = "A"
RIGHT_MOTOR_PORT = "D"
TURRET_MOTOR_PORT = "C"
US_SENSOR_PORT = 2
LEFT_LIGHT_PORT = 3          # probed: NXT light sensors on 3 and 4 (which is left/right: CHECK)
RIGHT_LIGHT_PORT = 4
MOTOR_DIRECTION = -1
WHEEL_RADIUS = 2.10
TRACK = 11.3
US_AHEAD = 14.5              # cm, ultrasonic pivot ahead of the axle (~10 cm behind the nose)
LIGHT_AHEAD = 5.0            # cm, light sensors ahead of the axle (CHECK)

TILE = 30.48

BASE_SPEED = 250             # deg/s (no wall-following, so it can go faster between lines)
APPROACH_SPEED = 70          # deg/s, near a wall ahead
LINE_SPEED = 100             # deg/s, near where the next line should be (sharper line edges)
LINE_WINDOW = 5.0            # cm either side of the expected line position
LIGHT_SPACING = 10.0         # cm between the two light sensors (CHECK)
MAX_SQUARE_DEG = 10.0        # ignore a squaring angle bigger than this (bad line reading)
TURN_SPEED = 90              # deg/s
TURRET_SPEED = 600           # deg/s
TURRET_SETTLE = 0.08         # s, let the sensor settle after rotating
COAST_TIME = 0.08            # s, motors keep going this long after set_dps(0) (MEASURE on the robot)

LINE_RATIO = 0.85            # line = reading below this fraction of the bare floor
MIN_LINE_GAP = 15.0          # cm, ignore a "line" this soon after the last one
SQUARE_MAX = 8.0             # cm of wheel travel to find the second sensor's line

TURN_START_BEFORE = 12.5     # cm, axle before the corner-tile middle when the turn starts
STOP_AHEAD = TILE / 2 + TURN_START_BEFORE - US_AHEAD   # reading to the wall ahead at that point (13.2 cm)
SLOW_AHEAD = 30.0            # cm, slow down when the wall ahead is this close
OPEN_SIDE = 30.0             # cm, side reading above this = no wall there
CENTRE_TOL = 1.5             # cm, re-centre if further off than this
CENTRE_DIST = 25.0           # cm, length of the sideways S-curve
CENTRE_MAX_DEG = 8.0         # deg, steepest the S-curve may angle the robot (the long nose swings ~3.4 cm at 8 deg)
SPIN1, FWD, ARC_R, ARC = 48.0, 3.0, 30.0, 42.0   # corner manoeuvre (from turn_study)

TIME_LIMIT = 115
MAX_SEGMENTS = 10
LOOP_DELAY = 0.01

# ==================================================================

left_motor = Motor(LEFT_MOTOR_PORT)
right_motor = Motor(RIGHT_MOTOR_PORT)
turret = Motor(TURRET_MOTOR_PORT)
us = EV3UltrasonicSensor(US_SENSOR_PORT)
left_light = NXTColorSensor(LEFT_LIGHT_PORT)
right_light = NXTColorSensor(RIGHT_LIGHT_PORT)

HT = TRACK / 2
CM_PER_DEG = math.pi / 180 * WHEEL_RADIUS
start_time = None
light_ref = {}


class Timeout(Exception):
    pass


def check_time():
    if time.time() - start_time > TIME_LIMIT:
        raise Timeout()


# ---------- motors ----------

def encoders():
    return (MOTOR_DIRECTION * left_motor.get_encoder(), MOTOR_DIRECTION * right_motor.get_encoder())


def set_speeds(l, r):
    left_motor.set_dps(MOTOR_DIRECTION * l)
    right_motor.set_dps(MOTOR_DIRECTION * r)


def stop(pause=0.25):
    set_speeds(0, 0)
    time.sleep(pause)


def wheels(l_cm, r_cm, dps):
    """Move the wheels l_cm and r_cm (signed), the faster one at dps. Stops early by the coast."""
    big = max(abs(l_cm), abs(r_cm))
    if big < 0.05:
        return
    tl, tr = abs(l_cm) / CM_PER_DEG, abs(r_cm) / CM_PER_DEG
    target = (tl + tr) / 2 - dps * COAST_TIME * (tl + tr) / 2 / max(tl, tr)
    l0, r0 = encoders()
    set_speeds(l_cm / big * dps, r_cm / big * dps)
    while True:
        l, r = encoders()
        if (abs(l - l0) + abs(r - r0)) / 2 >= target:
            break
        time.sleep(0.005)
    stop()


def arc(r_left, angle_deg, dps):
    """Rotate angle_deg (+ = left) about a point r_left cm to the left of the axle centre."""
    a = math.radians(angle_deg)
    wheels(a * (r_left - HT), a * (r_left + HT), dps)


# ---------- sensors ----------

def light_level(sensor):
    v = sensor.get_value()
    return None if v is None else sum(v[1:4])


def calibrate_light():
    for name, s in (("left", left_light), ("right", right_light)):
        vals = [light_level(s) for _ in range(10)]
        light_ref[name] = sorted(x for x in vals if x is not None)[len(vals) // 2]


def on_line(name, sensor):
    v = light_level(sensor)
    return v is not None and v < light_ref[name] * LINE_RATIO


def us_read(n=3):
    vals = []
    for _ in range(n):
        d = us.get_cm()
        vals.append(255.0 if d is None or d <= 0 else d)
        time.sleep(0.03)
    vals.sort()
    return vals[n // 2]


def turret_to(angle):
    """Point the ultrasonic: 0 = ahead, + = left (deg)."""
    cur = turret.get_encoder()
    diff = angle - cur
    if abs(diff) < 1:
        return
    sign = 1 if diff > 0 else -1
    target = abs(diff) - TURRET_SPEED * COAST_TIME
    start = cur
    turret.set_dps(sign * TURRET_SPEED)
    while abs(turret.get_encoder() - start) < target:
        time.sleep(0.005)
    turret.set_dps(0)
    time.sleep(TURRET_SETTLE)


def glance(n=3):
    turret_to(90)
    left = us_read(n)
    turret_to(-90)
    right = us_read(n)
    turret_to(0)
    return left, right


def glance_one(angle, n=3):
    turret_to(angle)
    d = us_read(n)
    turret_to(0)
    return d


# ---------- driving ----------

def recentre(offset):
    """offset = how far LEFT of the street centre the robot is (cm). Small capped S-curve."""
    shift = -offset
    if abs(shift) < CENTRE_TOL:
        return
    max_shift = CENTRE_DIST * math.radians(CENTRE_MAX_DEG) / 2
    shift = max(-max_shift, min(max_shift, shift))   # big offsets get fixed over several tiles
    half = CENTRE_DIST / 2
    radius = CENTRE_DIST ** 2 / (4 * abs(shift))
    ang = math.degrees(half / radius)
    s = 1 if shift > 0 else -1
    arc(s * radius, s * ang, BASE_SPEED)
    arc(-s * radius, -s * ang, BASE_SPEED)


def side_check(lines):
    """
    Look at one side (alternating), the other only if needed.
    Returns ("end", None) if both sides are open, else ("ok", offset_left_of_centre or None).
    """
    first = 90 if lines % 2 else -90
    d1 = glance_one(first)
    if d1 <= OPEN_SIDE:
        wall_dist = d1
        return "ok", (TILE / 2 - wall_dist) * (1 if first > 0 else -1)
    d2 = glance_one(-first)
    if d2 > OPEN_SIDE:
        return "end", None
    return "ok", (TILE / 2 - d2) * (1 if -first > 0 else -1)


def drive_segment(first_line_at):
    """
    Drive along one straight piece of street.
    first_line_at: cm of travel where the first grid line is expected under the light sensors.
    Returns ("corner", lines, left, right) or ("end", lines, None, None).
    """
    lines = 0
    expect = first_line_at
    hit = {}                     # sensor name -> travel when it first saw the current line
    l0, r0 = encoders()
    while True:
        check_time()
        l, r = encoders()
        travel = (l - l0 + r - r0) / 2 * CM_PER_DEG
        ahead = us.get_cm()
        ahead = 255.0 if ahead is None or ahead <= 0 else ahead
        near_line = abs(travel - expect) <= LINE_WINDOW or hit
        speed = APPROACH_SPEED if ahead < SLOW_AHEAD else (LINE_SPEED if near_line else BASE_SPEED)
        set_speeds(speed, speed)

        if ahead < STOP_AHEAD + 4 and us_read(5) < STOP_AHEAD + 1.0:
            stop()
            d = us_read(5)
            if d > STOP_AHEAD + 3:                 # junk readings, no wall there: keep going
                continue
            if abs(d - STOP_AHEAD) > 0.5:
                wheels(d - STOP_AHEAD, d - STOP_AHEAD, APPROACH_SPEED)
            left, right = glance(n=5)
            if (left > OPEN_SIDE) == (right > OPEN_SIDE):
                left, right = glance(n=5)          # ambiguous: look again
            return "corner", lines, left, right

        if travel > expect - LINE_WINDOW - 3:
            for name, sensor in (("left", left_light), ("right", right_light)):
                if name not in hit and on_line(name, sensor):
                    hit[name] = travel
        if len(hit) == 2 or (hit and travel - min(hit.values()) > 4.0):
            stop()
            lines += 1
            if len(hit) == 2:
                # left sensor first = robot angled to the right -> turn left by the angle
                corr = math.degrees(math.atan2(hit["right"] - hit["left"], LIGHT_SPACING))
                if 0.3 < abs(corr) < MAX_SQUARE_DEG:
                    arc(0, corr, TURN_SPEED)
            l, r = encoders()
            line_travel = (l - l0 + r - r0) / 2 * CM_PER_DEG - (travel - min(hit.values()))
            expect = line_travel + TILE
            hit = {}
            status, offset = side_check(lines)
            print(f"  line {lines}: offset {offset if offset is None else round(offset, 1)}")
            if status == "end":
                return "end", lines, None, None
            if offset is not None and us_read() > CENTRE_DIST + STOP_AHEAD + 5:
                recentre(offset)                   # (not when a wall ahead is too close for the S-curve)
        time.sleep(LOOP_DELAY)


def corner_turn(direction):
    """Spin-then-arc around the corner. direction: +1 = left, -1 = right."""
    arc(0, direction * SPIN1, TURN_SPEED)
    wheels(FWD, FWD, APPROACH_SPEED)
    arc(direction * ARC_R, direction * ARC, BASE_SPEED)


# ---------- mapping ----------

def map_street():
    segments = []

    def add(length_tiles, turn):
        segments.append({"length_cm": round(length_tiles * TILE, 1), "turn": turn, "tiles": length_tiles})
        with open("street_map.json", "w") as f:
            json.dump(segments, f, indent=2)

    from_corner = False
    try:
        while len(segments) < MAX_SEGMENTS:
            # where the first grid line should be: from the entrance line, the next line is a tile ahead;
            # after a corner turn the light sensors end ~9 cm past the corner's exit line
            first = TILE - LIGHT_AHEAD if not from_corner else TILE - 9.3
            event, lines, left, right = drive_segment(first)
            half = 0.5 if from_corner else 0.0
            if event == "end":
                add(lines + half, "end")
                print(f"End of street after {lines} lines")
                break
            l_open, r_open = left > OPEN_SIDE, right > OPEN_SIDE
            if l_open == r_open:
                add(lines + half + 0.5, "end")       # dead end or both open: can't tell, stop here
                print(f"Corner with left {left:.0f} / right {right:.0f}: no single open side, stopping")
                break
            name = "left" if l_open else "right"
            add(lines + half + 0.5, name)
            print(f"{name} turn after {lines} lines (sides L {left:.0f} R {right:.0f})")
            corner_turn(1 if l_open else -1)
            from_corner = True
    except Timeout:
        segments.append({"length_cm": 0, "turn": "timeout"})
        with open("street_map.json", "w") as f:
            json.dump(segments, f, indent=2)
        print("Time limit reached")
    return segments


def main():
    global start_time
    wait_ready_sensors()
    try:
        calibrate_light()
        start_time = time.time()
        segs = map_street()
        print("MAP:", [(s["tiles"] if "tiles" in s else "-", s["turn"]) for s in segs])
    finally:
        stop()
        turret.set_dps(0)
        reset_brick()


if __name__ == "__main__":
    main()
