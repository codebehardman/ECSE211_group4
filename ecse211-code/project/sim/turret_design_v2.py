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
SQUARE_SPEED = 50            # deg/s, squaring up on a line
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
LOOP_DELAY = 0.02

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

def square_up(first):
    """One light sensor just hit a line: pivot the other wheel forward until its sensor does too."""
    stop(0.15)
    other_name, other_sensor = ("right", right_light) if first == "left" else ("left", left_light)
    if on_line(other_name, other_sensor):
        return
    l0, r0 = encoders()
    if first == "left":
        set_speeds(0, SQUARE_SPEED)
    else:
        set_speeds(SQUARE_SPEED, 0)
    while True:
        l, r = encoders()
        moved = abs((r - r0) if first == "left" else (l - l0)) * CM_PER_DEG
        if on_line(other_name, other_sensor) or moved > SQUARE_MAX:
            break
        time.sleep(0.005)
    stop(0.15)


def recentre(left, right):
    """Both side walls seen: shift sideways with a small S-curve if off-centre."""
    if left > OPEN_SIDE or right > OPEN_SIDE:
        return
    shift = (left - right) / 2           # + = need to move left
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


def drive_segment():
    """
    Drive along one straight piece of street.
    Returns ("corner", lines, left, right) or ("end", lines, None, None).
    """
    lines = 0
    travel_at_line = -MIN_LINE_GAP
    l0, r0 = encoders()
    while True:
        check_time()
        l, r = encoders()
        travel = (l - l0 + r - r0) / 2 * CM_PER_DEG
        ahead = us.get_cm()
        ahead = 255.0 if ahead is None or ahead <= 0 else ahead
        speed = APPROACH_SPEED if ahead < SLOW_AHEAD else BASE_SPEED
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

        if travel - travel_at_line >= MIN_LINE_GAP:
            hit = "left" if on_line("left", left_light) else ("right" if on_line("right", right_light) else None)
            if hit:
                square_up(hit)
                lines += 1
                l, r = encoders()
                travel_at_line = (l - l0 + r - r0) / 2 * CM_PER_DEG
                if lines % 2 == 0:
                    left, right = glance()                 # both sides: end check + re-centre
                else:
                    left, right = glance_one(90), None     # one side; the other only if this is open
                    if left > OPEN_SIDE:
                        right = glance_one(-90)
                print(f"  line {lines}: sides L {left:.0f} R {right if right is None else round(right)}")
                if left > OPEN_SIDE and right is not None and right > OPEN_SIDE:
                    return "end", lines, None, None
                if right is not None:
                    recentre(left, right)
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
            event, lines, left, right = drive_segment()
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
