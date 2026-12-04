#!/usr/bin/env python3
"""
Street mapping library for the REBUILT robot (no turret). Used by phase11.py.

Hardware: left wheel B, right wheel D (paddle C, not used), ultrasonic S3 FIXED pointing straight to the
RIGHT (12 cm ahead of the axle, 9 cm right of the centre line: reads ~6 cm when centred in a street),
touch sensor S4 at the front tip pointing forward. Body: axle to front tip 20 cm, to back ~3 cm,
22 cm wide at the back wheels, track 17 cm.

Mapping (map_street): right-wall following.
  - Start: the robot is placed by hand, axle on the entrance line, centred, facing into the street.
    The right-wall reading there is the target distance.
  - Drive along holding that distance; the change in distance per cm driven gives the angle to the
    wall, used to correct the heading too.
  - Touch sensor pressed with the right wall still there = wall ahead = LEFT turn. The bump gives the
    exact position (nose on the wall): back up to the turn start, turn left.
  - Right wall gone (confirmed over a few cm) = the street turns right or ends: drive to the turn start,
    turn right, then look: wall on the right = it was a corner, keep mapping; nothing = end of street.
  - Corner turn (both ways): spin 90 - SHIFT_DEG, drive forward, spin SHIFT_DEG (a plain 90 deg spin
    doesn't fit in the street with this body).
  - Distances from the wheel encoders, snapped to the 30.48 cm grid.
  - Stall stop on all driving; stops if the touch sensor fires where no street wall can be.
"""

import math
import time
from utils.brick import Motor, EV3UltrasonicSensor, TouchSensor, reset_brick  # noqa: F401 (reset_brick for callers)

# ============================ SETTINGS ============================

LEFT_MOTOR_PORT = "B"
RIGHT_MOTOR_PORT = "D"
US_SENSOR_PORT = 3
TOUCH_SENSOR_PORT = 4
MOTOR_DIRECTION = -1          # drive motors mounted flipped on the old robots: CHECK on B/D (turn_calibrate11.py wheel)
WHEEL_RADIUS = 2.10           # cm (43.2 mm wheels; 2.10 matched driven distance on the old robot)
TRACK = 17.0                  # cm, wheel centre to wheel centre
# Spins in place: NOT MEASURED on this robot (turn_calibrate11.py spin 90). Starting guess: effective track =
# 1.27 x the real track, the ratio measured on the old robot.
SPIN_TRACK = 21.6             # cm, effective track for spins (TO CALIBRATE)
SPIN_SLIP = 0.0               # cm of wheel travel lost per spin (TO CALIBRATE)
SLIP_MIN_DEG = 30.0           # only spins at least this big get the slip allowance

BODY_FRONT = 20.0             # cm, axle to the front tip (the touch sensor)
BODY_BACK = 3.0               # cm, axle to the back
BODY_HALF = 11.0              # cm, half the widest part (22 cm at the back wheels)
NOSE_HALF = 7.0               # cm, half the width of the front (NOT MEASURED: touch sensor is 6.5 cm off centre)
US_AHEAD = 12.0               # cm, ultrasonic ahead of the axle
US_RIGHT = 9.0                # cm, ultrasonic right of the centre line (points straight right)

TILE = 30.48

DRIVE_SPEED = 150             # deg/s, wall following
SLOW_SPEED = 70               # deg/s, nose near a grid line where a wall ahead could be (bump coming)
BACK_SPEED = 80               # deg/s
TURN_SPEED = 90               # deg/s, wheel speed in spins
MIN_SPEED = 40                # deg/s, slowest wheel speed at the end of a precise move
WHEEL_RAMP = 60.0             # wheel deg over which precise moves slow down

# ---- right wall ----
US_MIN = 3.0                  # cm, readings below this are not real (the sensor's minimum range)
WALL_MAX = 25.0               # cm, a reading above this = no wall on the right
TARGET_RANGE = (2.5, 15.0)    # cm, believable start reading (centred: ~6)
GLITCH_JUMP = 6.0             # cm, a wall reading this far from the last good one is ignored as a glitch
KP = 6.0                      # deg/s of steering per cm off the target distance
KH = 3.0                      # deg/s of steering per deg of heading toward / away from the wall
MAX_CORR = 40.0               # deg/s, most steering (each wheel +/-)
SLOPE_WINDOW = 8.0            # cm of driving used to estimate the angle to the wall
MAX_HEADING = 20.0            # deg, bigger angles from the slope are not believed
OPEN_CONFIRM = 3.0            # cm driven with no wall before the wall counts as gone
OPEN_CONFIRM_CLOSE = 6.0      # cm, same when the robot was already too close (a lost echo, not an opening)
TOO_CLOSE = 2.5               # cm closer than the target = "too close" for the rule above
WALL_END_LAG = 1.5            # cm, the beam still sees the wall this far past its end

# ---- corners ----
# The front corners (20 cm ahead, NOSE_HALF to the side) reach hypot(20, NOSE_HALF) = 21.2 cm from the axle, so
# the axle has to be at least 21.2 - 15.24 = 5.9 cm before the corner-square middle to spin. A plain 90 deg spin
# then leaves the 22 cm-wide back wheels too far toward the inside of the new street, so: spin 90 - SHIFT_DEG,
# drive CORNER_STOP / sin(SHIFT_DEG) (lands on the new centre line), spin SHIFT_DEG. Checked against the walls
# with this body: stop 7.5, shift 20 -> 1.5 cm worst clearance (front 14 cm wide; ~0 if the front is 18 cm wide).
CORNER_MARGIN = 1.5           # cm
CORNER_STOP = math.hypot(BODY_FRONT, NOSE_HALF) - TILE / 2 + CORNER_MARGIN   # = 7.5 cm
SHIFT_DEG = 20.0              # deg
SLOW_BEFORE = 6.0             # cm, slow down when the nose is this close to a grid line (a wall ahead could be there)
TOUCH_TOL = 7.0               # cm, a bump further than this from a grid line is not a street wall -> stop

STALL_TIME = 0.6              # s: wheels turning < STALL_FRACTION x 0.5 of the commanded amount over this long
STALL_FRACTION = 0.3          #    = blocked -> stop
TIME_LIMIT = 115              # s (from start)
MAX_SEGMENTS = 10

# ==================================================================

CM_PER_DEG = math.pi / 180 * WHEEL_RADIUS

left_motor = right_motor = us = touch = None
log_file = None
t_start = time.time()


class Timeout(Exception):
    pass


class Stuck(Exception):
    pass


class Unexpected(Exception):
    """Something that can't be part of a street (e.g. a bump where no wall can be)."""
    pass


def log(phase, pos, raw, note=""):
    if log_file is None:
        return
    log_file.write("%.2f,%s,%.1f,%s,%s\n" % (time.time() - t_start, phase, pos, raw, note))
    log_file.flush()


def check_time():
    if time.time() - t_start > TIME_LIMIT:
        raise Timeout()


# ---------- motors ----------

def encoders():
    return (MOTOR_DIRECTION * left_motor.get_encoder(), MOTOR_DIRECTION * right_motor.get_encoder())


def travel_since(e0):
    l, r = encoders()
    return (l - e0[0] + r - e0[1]) / 2 * CM_PER_DEG


def set_speeds(l, r):
    left_motor.set_dps(MOTOR_DIRECTION * l)
    right_motor.set_dps(MOTOR_DIRECTION * r)


def stop(pause=0.15):
    set_speeds(0, 0)
    time.sleep(pause)


class StallWatch:
    """Over each STALL_TIME window the wheels must turn at least STALL_FRACTION x 0.5 of what the commanded
    speed asks for, else Stuck. Pauses count at most 0.1 s."""
    def __init__(self):
        self.reset()

    def reset(self):
        self.t = self.last = time.time()
        self.e = encoders()
        self.expect = 0.0

    def update(self, speed):
        now = time.time()
        self.expect += abs(speed) * min(now - self.last, 0.1)
        self.last = now
        if now - self.t >= STALL_TIME:
            l, r = encoders()
            done = (abs(l - self.e[0]) + abs(r - self.e[1])) / 2
            if self.expect > 30 and done < STALL_FRACTION * self.expect * 0.5:
                stop(0.1)
                raise Stuck("wheels blocked (%.0f of ~%.0f deg)" % (done, self.expect))
            self.reset()


def wheels(l_cm, r_cm, dps, watch_touch=False):
    """
    Move the wheels l_cm / r_cm (signed), faster wheel at dps, both in proportion; slow down over the
    last WHEEL_RAMP wheel deg. Stall stop. watch_touch: stop early if the touch sensor is pressed.
    Returns True if it stopped because of the touch sensor.
    """
    big = max(abs(l_cm), abs(r_cm))
    if big < 0.05:
        return False
    stop(0.05)
    total = big / CM_PER_DEG
    kl, kr = l_cm / big, r_cm / big
    e0 = encoders()
    t0 = time.time()
    stall = StallWatch()
    while time.time() - t0 < total / dps * 2 + 1.5:
        check_time()
        if watch_touch and touched():
            stop(0.1)
            return True
        l, r = encoders()
        done = (abs(l - e0[0]) * abs(kl) + abs(r - e0[1]) * abs(kr)) / (kl * kl + kr * kr)
        rem = total - done
        if rem <= 1.0:
            break
        speed = max(MIN_SPEED, min(dps, dps * rem / WHEEL_RAMP))
        set_speeds(kl * speed, kr * speed)
        stall.update(speed)
        time.sleep(0.005)
    stop(0.1)
    return False


def spin(angle_deg, dps=None):
    """Spin in place, + = left."""
    if abs(angle_deg) < 0.1:
        return
    travel = abs(math.radians(angle_deg)) * SPIN_TRACK / 2
    if abs(angle_deg) >= SLIP_MIN_DEG:
        travel += SPIN_SLIP
    s = 1 if angle_deg > 0 else -1
    wheels(-s * travel, s * travel, dps or TURN_SPEED)


# ---------- sensors ----------

def us_raw():
    """Right-wall reading in cm, 255 for nothing, None for an impossible reading (below US_MIN)."""
    d = us.get_cm()
    if d is None:
        return None
    if d <= 0 or d >= 255:
        return 255.0
    return d if d >= US_MIN else None


def us_median(n=5):
    vals = []
    for _ in range(n * 2):
        v = us_raw()
        if v is not None:
            vals.append(v)
        if len(vals) >= n:
            break
        time.sleep(0.03)
    return sorted(vals)[len(vals) // 2] if vals else None


def touched():
    try:
        return bool(touch.is_pressed())
    except Exception:
        return False


# ---------- corner turn ----------

def shift_dist():
    return CORNER_STOP / math.sin(math.radians(SHIFT_DEG))


def corner_end():
    """Where the turn leaves the axle, starting CORNER_STOP before the corner middle:
    (cm past the corner middle along the new street, cm toward the inside)."""
    return shift_dist() * math.cos(math.radians(SHIFT_DEG)), 0.0


def corner_turn(direction):
    """From CORNER_STOP before the corner middle: spin 90 - SHIFT_DEG, forward, spin SHIFT_DEG.
    direction: +1 = left, -1 = right."""
    spin(direction * (90 - SHIFT_DEG))
    d = shift_dist()
    wheels(d, d, SLOW_SPEED)
    spin(direction * SHIFT_DEG)


# ---------- grid ----------

def snap(value, half):
    t = value / TILE
    return (round(t - 0.5) + 0.5) if half else float(round(t))


def nearest_grid(x, half):
    return snap(x, half) * TILE


def next_grid(x, half):
    """First grid position at or ahead of x."""
    k = math.ceil(x / TILE - (0.5 if half else 0.0) - 1e-9)
    return (k + (0.5 if half else 0.0)) * TILE
