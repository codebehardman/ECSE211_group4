#!/usr/bin/env python3
"""
ECSE 211 - Final Project: Phase 1 street mapping test

Put the robot at the street entrance (between s1 and s2), centered and straight,
facing into the street. It follows the wall on the sensor's side (SENSOR_SIDE),
detects turns and the end of the street, then prints the street map and saves
it to street_map.json.

At the start it measures its distance to the wall and uses that as the target,
so it holds the same spot in the street the whole way. It steers on both the
distance to the wall and the wall's angle (how fast that distance changes as it
drives), so it stays parallel to the wall, including right after each turn.

Turn detection (sensor on the right, looking 45 deg forward-right):
  - Wall ahead (left turn): the side distance shrinks as the robot drives.
    Robot drives straight (no steering) while this builds up, moves to the middle
    of the corner tile and turns left 90 deg.
  - Wall disappears: either a right turn or the end of the street. The robot
    stops, turns 45 deg left so the sensor looks straight down the street, and
    turns back. A right turn always has a wall across the far side of the corner
    tile, at a distance the robot can work out (within BRANCH_MARGIN): drive to
    the middle of the corner tile and turn right 90 deg. Open floor = end of street.

CALIBRATE = True just prints the readings (robot doesn't move).
Stop any time with Ctrl+C.
"""

import json
import math
import time
from utils.brick import Motor, EV3UltrasonicSensor, wait_ready_sensors, reset_brick


# ============================ SETTINGS ============================

CALIBRATE = False         # True: only print sensor readings, robot doesn't move

# --- Hardware ---
LEFT_MOTOR_PORT = "A"
RIGHT_MOTOR_PORT = "D"
US_SENSOR_PORT = 2        # probed on the robot 2026-12-01: the ultrasonic is on port 2
MOTOR_DIRECTION = -1      # motors are mounted flipped; set to 1 if the robot drives backwards
WHEEL_RADIUS = 2.10       # cm
TRACK = 11.3              # cm, distance between the wheels
SENSOR_SIDE = "right"     # which side the ultrasonic is on: "left" or "right"
SENSOR_ANGLE_DEG = 45     # angle between the sensor and straight ahead (0 = forward, 90 = sideways)
SENSOR_AHEAD = 9.0        # cm, how far the sensor sits ahead of the wheel axle (measured)
SENSOR_OFFSET = 3.0       # cm, how far the sensor sits sideways from the robot's centre line (measured)

# --- Map ---
TILE = 30.48              # cm

# --- Wall following ---
AUTO_TARGET = True        # measure the wall distance at the start and hold it
TARGET_SIDE = 8.0         # cm, backup target if the start reading is bad
BASE_SPEED = 150          # deg/s
KP = 4                    # deg/s per cm of error (gentle, so the robot never angles much)
KD = 90                   # deg/s per (cm/cm) of wall angle: keeps the robot parallel to the wall
ANGLE_WINDOW = 6.0        # cm of driving used to measure the wall angle
SLOPE_LIMIT = 0.15        # cm per cm (~8.5 deg): steeper than this isn't the robot's angle, it's a wall ahead or a gap
AHEAD_SLOPE = 0.3         # side distance shrinking faster than this (cm per cm) = wall ahead: stop steering
MAX_CORRECTION = 40       # deg/s
MAX_AWAY = 12             # deg/s, steering AWAY from the wall is capped lower: "too close" readings are
                          # usually a wall ahead or a bad reading, and real drift toward the wall is slow

# --- Turn / end detection ---
CORNER_DROP = 1.0         # cm, side distance must fall this far below target ...
CORNER_RATE = 0.5         # ... while shrinking at least this fast (fraction of the expected rate)
CORNER_MAX_RATE = 2.5     # ... but not faster than this (a sudden drop is a bad reading, not a wall)
JUMP = 4.0                # cm, a reading this far from the last one is held back ...
JUMP_CONFIRM = 3          # ... until this many readings in a row agree with it
LOST_MARGIN = 6.0         # cm, side distance jumping this far above target = the wall ended
CONFIRM = 3               # readings in a row before we believe a corner
LOST_DIST = 4.0           # cm, the wall must be missing for this much driving before we believe it
BRANCH_MARGIN = 5.0       # cm, wall ahead within this of where a corner's far wall should be = turn, not the end
IGNORE_AFTER_TURN = 6.0   # cm, don't look for corners right after turning
TURN_SPEED = 90           # deg/s
SLOW_SPEED = 80           # deg/s, small position fixes

# --- Safety ---
TIME_LIMIT = 115          # s, phase 1 is 2 minutes
MAX_SEGMENTS = 10
LOOP_DELAY = 0.05         # s

# ==================================================================


left_motor = Motor(LEFT_MOTOR_PORT)
right_motor = Motor(RIGHT_MOTOR_PORT)
us_sensor = EV3UltrasonicSensor(US_SENSOR_PORT)

SIN_A = math.sin(math.radians(SENSOR_ANGLE_DEG))
COS_A = math.cos(math.radians(SENSOR_ANGLE_DEG))
TAN_A = math.tan(math.radians(SENSOR_ANGLE_DEG))
SIDE = 1 if SENSOR_SIDE == "left" else -1      # +1 = left, -1 = right


# ---------- motors and encoders ----------

def encoders():
    return (MOTOR_DIRECTION * left_motor.get_encoder(),
            MOTOR_DIRECTION * right_motor.get_encoder())


def set_speeds(left, right):
    left_motor.set_dps(MOTOR_DIRECTION * left)
    right_motor.set_dps(MOTOR_DIRECTION * right)


def stop():
    set_speeds(0, 0)
    time.sleep(0.3)


def deg_to_cm(deg):
    return math.radians(deg) * WHEEL_RADIUS


def drive(cm, speed=BASE_SPEED):
    """Drive straight cm (negative = backwards)."""
    target = abs(cm) / WHEEL_RADIUS * 180 / math.pi
    sign = 1 if cm >= 0 else -1
    l0, r0 = encoders()
    set_speeds(sign * speed, sign * speed)
    while True:
        l, r = encoders()
        if (abs(l - l0) + abs(r - r0)) / 2 >= target:
            break
        time.sleep(0.01)
    stop()


def turn(angle_deg):
    """Turn in place. Positive = left (counter-clockwise)."""
    target = abs(angle_deg) * TRACK / (2 * WHEEL_RADIUS)   # wheel degrees
    sign = 1 if angle_deg > 0 else -1
    l0, r0 = encoders()
    set_speeds(-sign * TURN_SPEED, sign * TURN_SPEED)
    while True:
        l, r = encoders()
        if (abs(l - l0) + abs(r - r0)) / 2 >= target:
            break
        time.sleep(0.01)
    stop()


# ---------- sensor ----------

def read_raw():
    """Raw ultrasonic reading in cm, or None if bad."""
    d = us_sensor.get_cm()
    if d is None or d <= 0:
        return None
    return d


def wait_for_wall_reading(timeout=3.0):
    """Median of real readings at the start (skips None while the sensor warms up)."""
    vals = []
    t0 = time.time()
    while len(vals) < 9 and time.time() - t0 < timeout:
        d = read_raw()
        if d is not None and d < 100:
            vals.append(d)
        time.sleep(0.05)
    if len(vals) < 5:
        return None
    vals.sort()
    return vals[len(vals) // 2]


def median_raw(n=5):
    vals = []
    for _ in range(n):
        d = read_raw()
        vals.append(255 if d is None else d)
        time.sleep(0.03)
    vals.sort()
    return vals[n // 2]


# ---------- mapping ----------

def wall_slope(pts):
    """
    How fast the side distance changes per cm driven (least squares), or None if
    there isn't enough data yet. About equal to the angle to the wall in radians:
    > 0 means the robot is angled away from the wall.
    """
    if len(pts) < 5 or pts[-1][0] - pts[0][0] < ANGLE_WINDOW * 0.6:
        return None
    n = len(pts)
    mt = sum(t for t, _ in pts) / n
    ms = sum(s for _, s in pts) / n
    var = sum((t - mt) ** 2 for t, _ in pts)
    if var <= 0:
        return None
    return sum((t - mt) * (s - ms) for t, s in pts) / var


def follow_until_event(log, start_time):
    """
    Follow the wall until a wall ahead or a lost wall.
    Returns (event, distance driven in cm, extra). event: "ahead", "lost", "timeout".
    extra = raw reading for "ahead", how far past the wall end for "lost".
    """
    l0, r0 = encoders()
    history = []            # (travel_cm, side_cm)
    last_side = TARGET_SIDE
    corner_count = 0
    lost_count = 0
    lost_start = None       # travel where the wall first went missing
    pending = 0             # readings in a row that jumped away from last_side
    corner_start = None     # travel where the wall-ahead pattern started
    corner_prev = None      # last side value while checking for a wall ahead
    wall_pts = []           # (travel_cm, side_cm) of trusted readings, for the wall angle

    while True:
        if time.time() - start_time > TIME_LIMIT:
            stop()
            l, r = encoders()
            return "timeout", (deg_to_cm(l - l0) + deg_to_cm(r - r0)) / 2, last_side

        l, r = encoders()
        travel = (deg_to_cm(l - l0) + deg_to_cm(r - r0)) / 2

        raw = read_raw()
        fresh = False                       # True only for a reading we actually trust
        if raw is None:
            side = last_side
        else:
            new = raw * SIN_A
            if abs(new - last_side) > JUMP:
                pending += 1
                if pending >= JUMP_CONFIRM:     # it stuck around, so it's real
                    side = new
                    pending = 0
                    history = []                # start the corner check fresh
                    wall_pts = []               # and the wall angle (it's a different wall now)
                    fresh = True
                else:
                    side = last_side            # hold the old value for now
            else:
                pending = 0
                side = new
                fresh = True
        last_side = side
        history.append((travel, side))
        if fresh:
            wall_pts.append((travel, side))
            while wall_pts and wall_pts[0][0] < travel - ANGLE_WINDOW:
                wall_pts.pop(0)

        # --- lost wall (turn toward the sensor side, or end of street) ---
        if side > TARGET_SIDE + LOST_MARGIN:
            lost_count += 1
            if lost_start is None:
                lost_start = travel
            if travel - lost_start >= LOST_DIST:
                stop()
                # double-check: look again while standing still.
                # (No "face straight" turn here: the encoders can't tell which way is
                # straight, a 1% wheel difference already looks like 5-10 deg per metre.)
                raw_check = median_raw()
                if raw_check * SIN_A <= TARGET_SIDE + LOST_MARGIN:
                    print(f"False alarm at {travel:.1f} cm (wall still there), continuing")
                    lost_count, lost_start = 0, None
                    last_side = raw_check * SIN_A
                    continue
                return "lost", travel, travel - lost_start   # (how far past the wall end we are)
        else:
            lost_count, lost_start = 0, None

        # --- wall ahead (turn away from the sensor side) ---
        dropping = False
        if travel > IGNORE_AFTER_TURN:
            past = [s for (t, s) in history if t <= travel - 3.0]
            # a wall ahead makes the side distance shrink by TAN_A cm per cm driven
            drop = (past[-1] - side) if past else 0
            dropping = CORNER_RATE * 3.0 * TAN_A <= drop <= CORNER_MAX_RATE * 3.0 * TAN_A
            if fresh:                       # held or missing readings don't count either way
                still_shrinking = corner_prev is None or side <= corner_prev + 0.3
                if side < TARGET_SIDE - CORNER_DROP and dropping and still_shrinking:
                    if corner_start is None:
                        corner_start = travel
                    corner_count += 1
                    corner_prev = side
                    # a real wall ahead keeps getting closer as we drive
                    if corner_count >= CONFIRM and travel - corner_start >= 1.0:
                        stop()
                        return "ahead", travel, side / SIN_A
                else:
                    corner_count, corner_start, corner_prev = 0, None, None

        # --- steering: distance to the wall + angle to the wall ---
        error = side - TARGET_SIDE          # > 0: too far from the wall -> steer toward it
        slope = wall_slope(wall_pts)        # > 0: driving away from the wall -> steer toward it
        corr = KP * error
        if slope is not None:
            corr += KD * max(-SLOPE_LIMIT, min(SLOPE_LIMIT, slope))
        corr = max(-MAX_AWAY, min(MAX_CORRECTION, corr))
        wall_ahead_building = dropping or (slope is not None and slope < -AHEAD_SLOPE)
        if lost_count or corner_count or wall_ahead_building:
            corr = 0                        # drive straight while a possible event builds up
        set_speeds(BASE_SPEED - SIDE * corr, BASE_SPEED + SIDE * corr)

        log.write("%.2f,%.1f,%s,%.1f\n" % (time.time() - start_time, travel, raw, side))
        log.flush()                         # save every line now, so a crash doesn't lose the log
        time.sleep(LOOP_DELAY)


def save_map(segments):
    """Write the map so far, so a crash or Ctrl+C doesn't lose it."""
    with open("street_map.json", "w") as f:
        json.dump(segments, f, indent=2)


def map_street():
    global TARGET_SIDE
    segments = []           # list of {"length_cm": ..., "turn": "left"/"right"/"end"}

    def add_segment(length_cm, turn_name):
        segments.append({"length_cm": round(length_cm, 1), "turn": turn_name})
        save_map(segments)

    if AUTO_TARGET:
        start_raw = wait_for_wall_reading()
        if start_raw is not None and start_raw * SIN_A < 30:
            TARGET_SIDE = start_raw * SIN_A
            print(f"Target wall distance: {TARGET_SIDE:.1f} cm (measured at start)")
        else:
            print(f"No good wall reading at the start, using {TARGET_SIDE} cm")
    start_time = time.time()

    with open("street_map_log.csv", "w") as log:
        log.write("time,travel_cm,raw_cm,side_cm\n")
        log.flush()

        while len(segments) < MAX_SEGMENTS:
            event, length, side = follow_until_event(log, start_time)

            if event == "ahead":
                # wall ahead: turn away from the sensor side
                name = "right" if SIDE == 1 else "left"
                front = side * COS_A        # (side holds the raw reading here) distance to the wall ahead
                adjust = front + SENSOR_AHEAD - TILE / 2
                adjust = max(-TILE / 2, min(TILE / 2, adjust))   # never move more than half a tile
                if abs(adjust) > 1.0:
                    drive(adjust, speed=SLOW_SPEED)
                length += adjust
                add_segment(length, name)
                print(f"{name.capitalize()} turn (wall ahead) after {length:.1f} cm")
                turn(-SIDE * 90)

            elif event == "lost":
                overshoot = side            # for "lost", this slot holds how far past the wall end we drove
                # how far the wall end is ahead of the axle
                # (the beam leaves the wall when its end is TARGET_SIDE / TAN_A ahead of the sensor)
                extra = TARGET_SIDE / TAN_A + SENSOR_AHEAD - overshoot

                # Turn toward the sensor side, or end of street? Turn away from the sensor
                # side so the sensor looks straight down the street. A turn toward the
                # sensor side always has a wall across the far side of the corner tile,
                # at a distance we can work out. The end of the street is open floor.
                turn(-SIDE * SENSOR_ANGLE_DEG)
                sensor_fwd = SENSOR_AHEAD * COS_A + SENSOR_OFFSET * SIN_A
                expect = extra + TILE - sensor_fwd
                raw = median_raw()
                if raw > expect + BRANCH_MARGIN:
                    # second look before calling it the end: one bad median
                    # (e.g. a dropout) shouldn't end the mapping at a real turn
                    time.sleep(0.1)
                    raw = min(raw, median_raw())
                turn(SIDE * SENSOR_ANGLE_DEG)   # face down the street again

                if raw <= expect + BRANCH_MARGIN:
                    name = "left" if SIDE == 1 else "right"
                    drive(extra + TILE / 2)     # to the middle of the corner tile
                    add_segment(length + extra + TILE / 2, name)
                    print(f"{name.capitalize()} turn after {length:.1f} cm "
                          f"(wall across the corner at {raw} cm, expected {expect:.0f})")
                    turn(SIDE * 90)
                else:
                    add_segment(length + extra, "end")
                    print(f"End of street after {length:.1f} cm "
                          f"(ahead: {raw} cm, a turn would show ~{expect:.0f})")
                    break

            else:   # timeout
                add_segment(length, "timeout")
                print("Time limit reached")
                break

    return segments


def print_map(segments):
    print("\n===== STREET MAP =====")
    for i, s in enumerate(segments, 1):
        tiles = s["length_cm"] / TILE
        print(f"{i}. straight {s['length_cm']:.1f} cm (~{tiles:.1f} tiles), then {s['turn']}")
    save_map(segments)
    print("Saved to street_map.json and street_map_log.csv")


def calibrate():
    print("CALIBRATE mode: robot won't move. Ctrl+C to stop.")
    while True:
        raw = read_raw()
        side = None if raw is None else raw * SIN_A
        print(f"raw: {raw} cm    side: {side if side is None else round(side, 1)} cm")
        time.sleep(0.2)


def main():
    wait_ready_sensors()
    try:
        if CALIBRATE:
            calibrate()
        else:
            print("Mapping the street...")
            segments = map_street()
            print_map(segments)
    except KeyboardInterrupt:
        print("Stopped by user.")
    finally:
        stop()
        reset_brick()


if __name__ == "__main__":
    main()
