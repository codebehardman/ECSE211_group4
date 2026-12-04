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
  - Right wall gone (confirmed over a few cm) = the street turns right or ends. A right corner always has
    a wall straight ahead (the far side of the corner square); the end of the street doesn't. So drive on,
    slowly near where that wall would be: bump = right corner (exact position, back up, turn right);
    no bump by END_SEARCH past it = end of street, stop. (Looking right after a right turn can't tell the
    two apart: the sensor then sees the end of the wall that just ended, in both cases.)
  - Corner turn: spin 90 - shift, drive forward, spin shift (a plain 90 deg spin doesn't fit in the
    street with this body); separate settings for left and right turns (the sensor sticks out on the right).
  - Distances from the wheel encoders, reset at every grid line the two light sensors cross (so street
    lengths come from the lines), snapped to the 30.48 cm grid. The left/right timing of each line also
    corrects the heading.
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
LIGHT_LEFT_PORT = 1           # EV3 colour sensor, reflected red
LIGHT_RIGHT_PORT = 2          # NXT colour sensor, red LED (raw)
MOTOR_DIRECTION = -1          # drive motors mounted flipped on the old robots: CHECK on B/D (turn_calibrate11.py wheel)
WHEEL_RADIUS = 2.065          # cm (43.2 mm wheels): grid lines 30.48 cm apart read 31.0 cm with 2.10 (line test)
TRACK = 17.0                  # cm, wheel centre to wheel centre
# Spins in place: turn_calibrate11.py spin 90 with 21.6 turned ~120 deg right (and came back slightly short
# turning left) -> 2 x 16.99 cm / 2.09 rad = 16.2. With 16.3: ~88 deg right, back to the start turning
# left -> 2 x 12.85 / 1.536 rad = 16.7.
SPIN_TRACK = 16.7             # cm, effective track for spins (measured, see above)
SPIN_SLIP = 0.0               # cm of wheel travel lost per spin (TO CALIBRATE)
SLIP_MIN_DEG = 30.0           # only spins at least this big get the slip allowance

BODY_FRONT = 25.0             # cm, axle to the front (robot treated as a 27 x 22 cm rectangle, axle 2 cm from the back)
BODY_BACK = 2.0               # cm, axle to the back
TOUCH_AHEAD = 23.0            # cm, axle to where the touch sensor fires (2 cm behind the front of the rectangle: two bumps
                              # read the nose 1.1 and 2.6 cm past the wall with 25, right after grid lines had fixed the
                              # position). Used for every bump position and the back-up before a turn.
BODY_HALF = 11.0              # cm, half the widest part (22 cm at the back wheels)
NOSE_HALF = 11.0              # cm, half the width at the front (full 22 cm rectangle)
US_AHEAD = 12.75              # cm, ultrasonic (middle) ahead of the axle; its housing spans SENSOR_X
US_RIGHT = 7.0                # cm, ultrasonic face right of the centre line (points straight right; moved in from
                              # 11.3 on 2026-12-04): centred in a street it reads 15.24 - 7 = ~8.2 cm
SENSOR_X = (10.0, 15.5)       # cm ahead of the axle, front-to-back extent of the sensor housing (measured)

TILE = 30.48
CENTRED = TILE / 2 - US_RIGHT   # = 8.2 cm, what the sensor reads with the robot centred

DRIVE_SPEED = 150             # deg/s, steered straights / ramp-down speed
WALL_SPEED = 150              # deg/s, wall following in a street (phase11.py raises it for the mapping)
SLOW_SPEED = 70               # deg/s, nose near a grid line where a wall ahead could be (bump coming)
BACK_SPEED = 80               # deg/s
TURN_SPEED = 90               # deg/s, wheel speed in spins
MIN_SPEED = 40                # deg/s, slowest wheel speed at the end of a precise move
WHEEL_RAMP = 60.0             # wheel deg over which precise moves slow down

# ---- right wall ----
US_MIN = 3.0                  # cm, readings below this are not real (the sensor's minimum range)
WALL_MAX = 25.0               # cm, a reading above this = no wall on the right
TARGET_RANGE = (2.5, 15.0)    # cm, believable start reading (centred: ~6)
WALL_ABOVE = 4.5              # cm: a wall beside the robot can't read more than this above the target (the 22 cm
                              # back would be against the left wall first): further = not the wall beside us
AFTER_TURN_ALLOW = 3.0        # cm: right after a turn the robot can be crooked / off-centre, so the wall counts up to
                              # this above its first reading, until the robot is back within WALL_ABOVE of the target
GLITCH_JUMP = 6.0             # cm, a wall reading this far from the last good one is ignored as a glitch
# Steering: the distance error asks for an angle toward / away from the wall (K_ANGLE deg per cm, at most
# MAX_APPROACH deg), and the wheels steer to that angle. So a big error (e.g. 10 cm too far after a bad turn)
# makes the robot ease back at <= MAX_APPROACH deg instead of diving into the wall.
K_ANGLE = 2.0                 # deg of approach angle per cm off the target distance
MAX_APPROACH = 8.0            # deg, steepest angle toward / away from the wall
KH = 3.0                      # deg/s of steering per deg of heading error
MAX_CORR = 25.0               # deg/s, most steering (each wheel +/-)
SLOPE_BLEND = 0.15            # how much each new wall-slope estimate pulls the wheel-encoder heading
SLOPE_WINDOW = 8.0            # cm of driving used to estimate the angle to the wall
MAX_HEADING = 35.0            # deg, bigger angles from the slope are not believed (20 rejected a real ~27 deg lean
                              # after a turn: the robot drove into the right wall)
OPEN_CONFIRM = 3.0            # cm driven with no wall before the wall counts as gone
OPEN_CONFIRM_CLOSE = 6.0      # cm, same when the robot was already too close (a lost echo, not an opening)
TOO_CLOSE = 2.5               # cm closer than the target = "too close" for the rule above
WALL_END_LAG = 1.5            # cm, the beam still sees the wall this far past its end

# ---- grid lines (light sensors pointing down) ----
LEFT_THRESHOLD = 17           # EV3 reflected red: floor ~21, line ~11-12 (line test, moving)
RIGHT_THRESHOLD = 445         # NXT red LED raw: floor ~488, line ~401-409
LIGHT_AHEAD = 7.0             # cm, light sensors ahead of the axle
LIGHT_SEP = 18.5              # cm, left to right sensor (21 cm end to end; not measured exactly)
LIGHT_OFFSET = 1.0            # cm, the left sensor sees a line this much later than the right when the robot is
                              # square (mounting difference). +0.45 on the first line with the robot placed square;
                              # ~+0.6 implied in the street (robot parallel to the wall); with -0.1 the steer-by-lines
                              # test held the robot visibly pointing right (~2 deg); with 0.5 and 0.8 still slightly right.
                              # Each 0.3 cm = ~1 deg (higher = straighter to the left).
LINE_MIN_WIDTH = 0.3          # cm, darker stretch shorter than this = noise
LINE_PAIR_MAX = 8.0           # cm of driving within which the left and right sightings are the same line
LINE_MAX_FIX = 8.0            # cm, a line further than this from where the position says is not trusted
LINE_MAX_DEG = 15.0           # deg, a bigger heading from a line is not trusted

# ---- corners ----
# Turn: from "stop" cm before the corner-square middle, spin 90 - shift, drive forward so the axle ends "inside" cm
# toward the inside of the new street, spin shift. Checked against the walls with this body (front 14 cm wide)
# plus the ultrasonic housing (x 10-15.5 cm) and the light sensors (7 cm ahead, +-10.5 cm). Set when the ultrasonic
# stuck out 11.3 cm (left turns had to end 2 cm inside); with it at 7 cm both turns have ~1.55 cm. Kept as tuned.
# 27 x 22 rectangle: the front corners reach hypot(25, 11) = 27.3 cm from the axle -> stop 27.3 - 15.24 + 1.5 = 13.6 cm
# before the corner middle so they clear the wall ahead in the first spin. Shift 40 keeps the end 16 cm past the corner
# middle (nose 41 cm), short of the wall ahead of a corner one square later (45.7). Not geometry-checked: tune on the robot.
CORNER = {+1: {"stop": 13.6, "shift": 40.0, "inside": 0.0},     # left
          -1: {"stop": 13.6, "shift": 40.0, "inside": 0.0}}     # right
# Hand-set: both spins of a turn are multiplied by this. Left turns overturned on the street (robot leaned left
# after them), so they are cut a bit.
TURN_SCALE = {+1: 1.00,       # left  (1.05 overturned: wheels caught the left edge of the street)
              -1: 0.95}       # right (1.00 and 1.05 came out pointing left -> bad maps)
SLOW_BEFORE = 6.0             # cm, slow down when the nose is this close to a grid line (a wall ahead could be there)
TOUCH_TOL = 4.0               # cm, a bump further than this from a grid line is not a street wall -> stop
BUMP_MAX_ANGLE = 10.0         # deg, a bump while angled more than this to the street is not the wall ahead -> stop
END_SEARCH = 7.0              # cm past where the wall ahead would be before calling it the end of the street
SIDE_TOUCH_MAX = 3            # touches per street piece that can't be the wall ahead, before stopping the run
SIDE_BACK = 3.0               # cm to back off after such a touch
SIDE_TURN = 8.0               # deg to turn right (away from the left wall) after it
SIDESTEP_MIN = 3.0            # cm: after a turn, a right wall this much closer than expected -> sidestep away first
SIDESTEP_DEG = 15.0           # deg: sidestep = spin left this, forward, spin right this (30 swung the front-left
                              # corner into the left wall: 25 sin a + 11 cos a must stay well under 15.24 + offset)
SIDESTEP_MAX = 18.0           # cm, longest forward move in a sidestep
TURN_CHECK = 6.0              # cm, after a turn a right wall further than target + this = the turn went wrong -> stop

STALL_TIME = 1.2              # s: wheels turning < STALL_FRACTION x 0.5 of the commanded amount over this long
STALL_FRACTION = 0.15         #    = blocked -> stop (made less touchy: wires dragging on a wall slowed the wheels
                              #    without the robot being stuck; was 0.6 s / 0.3)
TIME_LIMIT = 180              # s (from start; mapping only, no trip to or from the origin)
MAX_SEGMENTS = 10

# ==================================================================

CM_PER_DEG = math.pi / 180 * WHEEL_RADIUS

left_motor = right_motor = us = touch = None
light_left = light_right = None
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
    def __init__(self, window=None, fraction=None):
        self.window = window or STALL_TIME
        self.fraction = fraction if fraction is not None else STALL_FRACTION * 0.5
        self.reset()

    def reset(self):
        self.t = self.last = time.time()
        self.e = encoders()
        self.expect = 0.0

    def update(self, speed):
        now = time.time()
        self.expect += abs(speed) * min(now - self.last, 0.1)
        self.last = now
        if now - self.t >= self.window:
            l, r = encoders()
            done = (abs(l - self.e[0]) + abs(r - self.e[1])) / 2
            if self.expect > 30 and done < self.fraction * self.expect:
                stop(0.1)
                raise Stuck("wheels blocked (%.0f of ~%.0f deg)" % (done, self.expect))
            self.reset()


def wheels(l_cm, r_cm, dps, watch_touch=None, step=None, stall=None):
    """
    Move the wheels l_cm / r_cm (signed), faster wheel at dps, both in proportion; slow down over the
    last WHEEL_RAMP wheel deg. Stall stop. watch_touch: stop as soon as the touch sensor is pressed
    (default: on for every move except straight backing up, which moves away from what was touched).
    step: called every loop (e.g. to watch for grid lines). stall: (window s, fraction) for a quicker stall
    stop than the default. Returns True if it stopped because of the touch sensor.
    """
    if watch_touch is None:
        watch_touch = not (l_cm < 0 and r_cm < 0)
    big = max(abs(l_cm), abs(r_cm))
    if big < 0.05:
        return False
    stop(0.05)
    total = big / CM_PER_DEG
    kl, kr = l_cm / big, r_cm / big
    e0 = encoders()
    t0 = time.time()
    stall = StallWatch(*stall) if stall else StallWatch()
    while time.time() - t0 < total / dps * 2 + 1.5:
        check_time()
        if watch_touch and touched():
            stop(0.1)
            return True
        if step is not None:
            step()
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


def spin_tracked(angle_deg):
    """Spin (stops on a touch); returns (touched, degrees actually turned, from the encoders)."""
    e0 = encoders()
    t = spin(angle_deg)
    l, r = encoders()
    done = math.degrees(((r - e0[1]) - (l - e0[0])) / 2 * CM_PER_DEG / (SPIN_TRACK / 2))
    return bool(t), done


def spin(angle_deg, dps=None, stall=None):
    """Spin in place, + = left."""
    if abs(angle_deg) < 0.1:
        return
    travel = abs(math.radians(angle_deg)) * SPIN_TRACK / 2
    if abs(angle_deg) >= SLIP_MIN_DEG:
        travel += SPIN_SLIP
    s = 1 if angle_deg > 0 else -1
    return wheels(-s * travel, s * travel, dps or TURN_SPEED, stall=stall)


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


def light_values():
    """(left, right) raw readings, None if a sensor is missing or gave nothing."""
    out = []
    for sensor in (light_left, light_right):
        v = None
        if sensor is not None:
            try:
                v = sensor.get_value()
            except Exception:
                v = None
        out.append(v if isinstance(v, (int, float)) else None)
    return out


class LineWatch:
    """
    Feeds on the axle position; reports a grid line once both sensors (or one, if the other missed it)
    have crossed it: (axle position when the sensors were on the line, heading in deg or None).
    Heading + = pointing left: the left sensor then reaches the line later.
    """
    def __init__(self):
        self.dark = {"L": None, "R": None}
        self.seen = {"L": None, "R": None}

    def update(self, pos):
        lv, rv = light_values()
        for side, v, thr in (("L", lv, LEFT_THRESHOLD), ("R", rv, RIGHT_THRESHOLD)):
            if v is None:
                continue
            d = self.dark[side]
            if v < thr:
                if d is None:
                    self.dark[side] = [pos, pos]
                else:
                    d[1] = pos
            elif d is not None:
                if d[1] - d[0] >= LINE_MIN_WIDTH:
                    self.seen[side] = (d[0] + d[1]) / 2
                self.dark[side] = None
        L, R = self.seen["L"], self.seen["R"]
        if L is not None and R is not None:
            self.seen = {"L": None, "R": None}
            if abs(L - R) <= LINE_PAIR_MAX:
                off = (L - R) - LIGHT_OFFSET
                return ((L + R) / 2, math.degrees(math.atan2(off, LIGHT_SEP)))
            return (max(L, R), None)                   # too far apart: keep the later one only
        for side in ("L", "R"):
            v = self.seen[side]
            if v is not None and pos - v > LINE_PAIR_MAX and self.dark["R" if side == "L" else "L"] is None:
                self.seen[side] = None
                return (v, None)                       # the other sensor missed it
        return None


def line_fix(line_pos, half):
    """Axle position when the sensors were on a line -> correction to add (cm), or None if not believable."""
    at = line_pos + LIGHT_AHEAD
    fix = nearest_grid(at, half) - at
    return fix if abs(fix) <= LINE_MAX_FIX else None


def touched():
    try:
        return bool(touch.is_pressed())
    except Exception:
        return False


# ---------- corner turn ----------

def bump_back(direction):
    """cm to back up from "nose on the wall ahead" (axle TILE/2 - TOUCH_AHEAD past the corner middle)
    to the turn start."""
    return CORNER[direction]["stop"] - (TOUCH_AHEAD - TILE / 2)


def shift_dist(direction):
    c = CORNER[direction]
    return (c["stop"] - c["inside"]) / math.sin(math.radians(c["shift"]))


def corner_end(direction):
    """Where the turn leaves the axle: (cm past the corner middle along the new street, cm toward the inside)."""
    c = CORNER[direction]
    return shift_dist(direction) * math.cos(math.radians(c["shift"])), c["inside"]


STEP_DEG = 3.0                # deg per step in the last part of a corner turn
STEP_WINDOW = 6.0             # deg: the stepped part runs from (shift - this) to at most (shift + this); 12 let an
                              # off-centre robot stop a left turn ~10 deg early (it read "far enough" too soon)
STEP_TOL = 0.5                # cm around the expected right-wall reading
TOUCH_BACKOFF = 2.0           # cm to back off when the touch sensor fires during a turn
TURN_STALL = (0.5, 0.3)       # turn moves: wheels under 30% of the commanded amount over 0.5 s = a wheel / light
                              # sensor caught on a wall edge (the touch sensor can't feel the sides) -> back off, go on
TURN_OUTSIDE = 2.0            # cm: start a corner turn this far toward the outside of the corner (away from the inside
                              # wall edge, which the right side / wheels clipped: ~0.1 cm clearance centred, ~1.3 with
                              # 2 cm; the outer wall is touched either way and handled by the touch rule)
OUTSIDE_MAX_DEG = 6.0         # deg, steepest heading used to drift that way while looking for the wall ahead
outside_done = [0.0]          # cm actually drifted toward the outside in the last look_for_wall_ahead
OPEN_TURN_SPEED = 150         # deg/s, spins and forward move of corner turns on open floor (90 / 70 in a street)


turn_touched = [False]        # the touch sensor fired during the last corner turn
spin_backoff = [0.0]          # cm backed off after touches during the spins of the last turn


def turn_move(fn, what):
    """Run one move of a corner turn; on a touch, or the wheels held back by a wall edge (quick stall stop):
    stopped already, back off TOUCH_BACKOFF and go on."""
    try:
        hit = fn()
        why = "touch"
    except Stuck as e:
        stop(0.1)
        hit, why = True, "caught on a wall edge (%s)" % e
    if hit:
        turn_touched[0] = True
        log("turn-touch", 0, "", "%s during %s: stopped, backing off %.1f cm" % (why, what, TOUCH_BACKOFF))
        print(f"  {why.split(' (')[0]} during the {what}: stopped, backing off", flush=True)
        wheels(-TOUCH_BACKOFF, -TOUCH_BACKOFF, BACK_SPEED)
        if "spin" in what or "step" in what or "plan" in what:
            spin_backoff[0] += TOUCH_BACKOFF
        return True
    return False


def corner_turn(direction, expect=None, stepped=True, fast=False):
    """From CORNER[direction]["stop"] before the corner middle: spin 90 - shift, forward, then the last
    spin in STEP_DEG steps, reading the right wall after each one. The wall of the new street is then
    on the right: a left turn stops as soon as the reading is no longer below expect (turning further
    swings the nose away from that wall: too far); a right turn keeps going until the reading is down to
    expect (before that the nose still points away from the wall: not far enough). The stepped part stays
    within STEP_WINDOW of the planned angle; with no usable wall reading it ends at the planned angle.
    Every move stops on the touch sensor or when a wheel gets caught. direction: +1 = left, -1 = right.
    fast: open floor, OPEN_TURN_SPEED for every move."""
    if expect is None:
        expect = CENTRED
    turn_touched[0] = False
    spin_backoff[0] = 0.0
    sh = CORNER[direction]["shift"]
    k = TURN_SCALE[direction]
    ts = OPEN_TURN_SPEED if fast else TURN_SPEED
    fs = OPEN_TURN_SPEED if fast else SLOW_SPEED
    turn_move(lambda: spin(direction * (90 - sh) * k, ts, TURN_STALL), "first spin")
    d = shift_dist(direction)
    e0 = encoders()
    short = 0.0
    if turn_move(lambda: wheels(d, d, fs, stall=TURN_STALL), "forward move"):
        short = max(d - travel_since(e0), 0.0)        # travel_since includes the back-off
        log("turn-touch", 0, "", "forward move cut short, %.1f cm left out" % short)
    if stepped and turn_touched[0]:                   # a touch already moved the robot off its planned spot: the
        stepped = False                               # right-wall reading would stop the turn too early (too close)
        log("turn-step", 0, "", "touch earlier in this turn: last spin in one go, no wall check")
    if not stepped:                                   # open floor: no wall to check against, one spin
        turn_move(lambda: spin(direction * sh * k, ts, TURN_STALL), "second spin")
        log("turn-end", sh * k, "", "last spin in one go")
        return short * math.cos(math.radians(sh)) + spin_backoff[0]
    turned = (sh - STEP_WINDOW) * k
    turn_move(lambda: spin(direction * turned, None, TURN_STALL), "second spin")
    plan, top = sh * k, (sh + STEP_WINDOW) * k
    done = False
    while turned + STEP_DEG <= top + 0.01:
        check_time()
        turn_move(lambda: spin(direction * STEP_DEG), "turn step")
        turned += STEP_DEG
        r = us_median(3)
        log("turn-step", turned, r, "expect %.1f" % expect)
        if r is None:                                 # too close to read
            ok = direction < 0                        # left: nose into the wall, keep turning; right: overturned
        elif r > WALL_MAX:
            ok = False                                # no wall seen yet: keep turning
        elif direction > 0:
            ok = r >= expect - STEP_TOL
        else:
            ok = r <= expect + STEP_TOL
        if ok and turned >= plan - STEP_WINDOW + STEP_DEG:
            done = True
            break
    if not done:                                      # never matched: use the planned angle
        log("turn-step", turned, "", "no match: back to the planned %.1f" % plan)
        turn_move(lambda: spin(direction * (plan - turned)), "turn back to plan")
        turned = plan
    log("turn-end", turned, "", "last spin %.1f deg (planned %.1f)" % (turned, plan))
    # cm the robot ends short of the planned spot, along the new street (a back-off during the last spin is
    # almost straight back along the new street)
    return short * math.cos(math.radians(sh)) + spin_backoff[0]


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


# ---------- one straight piece: follow the right wall ----------

def fit_slope(pts):
    n = len(pts)
    if n < 4:
        return None
    mp = sum(p for p, _ in pts) / n
    md = sum(d for _, d in pts) / n
    var = sum((p - mp) ** 2 for p, _ in pts)
    if var < 1.0:
        return None
    return sum((p - mp) * (d - md) for p, d in pts) / var


def wall_eq(raw, heading):
    """The sensor is US_AHEAD in front of the axle: turning moves it toward / away from the wall even when
    the axle doesn't. Reading as it would be if the robot were straight at this axle position."""
    hr = math.radians(heading)
    return raw * math.cos(hr) - US_AHEAD * math.sin(hr) + US_RIGHT * (math.cos(hr) - 1)


def follow_wall(start_ref, half, target, first=None, stop_at=None):
    """
    Follow the right wall from start_ref (axle position in this street piece's frame: 0 = entrance
    line; after a corner: cm past the corner middle). half: grid lines at (k + 1/2) tiles.
    Returns ("bump", pos, (nose, right_wall)) when the touch sensor fires (right_wall: a fresh reading
    while stopped finds the right wall -> left turn; no wall -> right turn),
    or ("open", pos, wall_end) when the right wall is gone (right turn or end of street).
    first: the right-wall reading right after a turn (None at the entrance): until the robot is back near the
    target, a wall up to AFTER_TURN_ALLOW above it still counts as the wall beside us.
    stop_at: (driving a known map) stop when the axle reaches this position: returns ("reached", pos, None).
    """
    e0 = encoders()
    ref = [start_ref]
    pos = lambda: ref[0] + travel_since(e0)
    lines = LineWatch()
    hist = []                       # (pos, reading) good wall readings, for the angle to the wall
    recent = []                     # last good readings, for a running median
    last_good = target
    open_since = None               # position where the wall first read as gone
    seen_wall = False               # any wall reading in this piece yet
    heading = 0.0                   # deg to the wall, + = pointing away (left); wheel encoders + wall slope
    last_enc = encoders()
    limit = target + WALL_ABOVE     # farthest reading that still counts as the wall beside us
    if first is not None and first <= WALL_MAX:
        limit = max(limit, first + AFTER_TURN_ALLOW)
        log("follow", start_ref, first, "after a turn: wall counts up to %.1f until back near the target" % limit)
    stall = StallWatch()
    side_touches = 0
    while True:
        check_time()
        p = pos()
        if stop_at is not None and p >= stop_at:
            stop(0.1)
            log("reached", p, "", "stop at %.1f" % stop_at)
            return ("reached", pos(), None)
        pressed = touched()
        raw = us_raw()
        pressed = pressed or touched()
        l, r = encoders()
        heading += math.degrees(((r - last_enc[1]) - (l - last_enc[0])) * CM_PER_DEG / TRACK)
        last_enc = (l, r)
        ev = lines.update(p)
        if ev is not None:
            line_pos, line_heading = ev
            fix = line_fix(line_pos, half)
            if fix is None:
                log("line", p, "", "line at %.1f is %.1f+ cm off the grid: ignored" % (line_pos + LIGHT_AHEAD, LINE_MAX_FIX))
            else:
                ref[0] += fix
                hist = [(q + fix, d) for q, d in hist]
                if open_since is not None:
                    open_since += fix
                p = pos()
                note = "grid line at %.1f: position %+.1f cm" % (line_pos + LIGHT_AHEAD + fix, fix)
                if line_heading is not None and abs(line_heading) <= LINE_MAX_DEG:
                    note += ", heading %.1f -> %.1f" % (heading, line_heading)
                    heading = line_heading
                log("line", p, "", note)
        if pressed or touched():
            stop(0.1)
            p = pos()
            nose = p + TOUCH_AHEAD
            g = nearest_grid(nose, half)
            why = None
            if abs(nose - g) > TOUCH_TOL:
                why = "bump at %.1f cm, %.1f cm from any grid line: not a street wall" % (nose, abs(nose - g))
            elif abs(heading) > BUMP_MAX_ANGLE:
                why = "bump while %.0f deg crooked: hit a side wall, not the wall ahead" % heading
            if why is not None:
                if side_touches >= SIDE_TOUCH_MAX:
                    raise Unexpected(why)
                # the touch sensor sits on the front-left: a touch that can't be the wall ahead is the left wall.
                # Back off, turn a little right (away from it), carry on following.
                side_touches += 1
                log("side-touch", p, "", why + ": backing off %.0f, turning %.0f right" % (SIDE_BACK, SIDE_TURN))
                print(f"  touch that isn't the wall ahead ({why.split(':')[0]}): backing off, turning away, "
                      f"carrying on", flush=True)
                wheels(-SIDE_BACK, -SIDE_BACK, BACK_SPEED)
                spin(-SIDE_TURN)
                heading -= SIDE_TURN
                last_enc = encoders()
                stall.reset()
                continue
            d = us_median(5)
            right_wall = d is None or d <= WALL_MAX       # None = too close to read = wall
            log("bump", p, d, "nose %.1f, right wall: %s" % (nose, right_wall))
            return ("bump", p, (nose, right_wall))
        corr = 0.0
        if raw is None:
            log("follow", p, "", "impossible reading (too close?)")
            corr = -MAX_CORR / 2                         # too close to read: steer left, away from the wall
        elif raw <= WALL_MAX and wall_eq(raw, heading) <= limit:
            if hist and abs(raw - last_good) > GLITCH_JUMP:
                log("follow", p, raw, "glitch, ignored")
            else:
                if open_since is not None:
                    log("follow", p, raw, "wall back after %.1f cm" % (p - open_since))
                open_since = None
                seen_wall = True
                last_good = raw
                eq = wall_eq(raw, heading)
                if limit > target + WALL_ABOVE and eq <= target + WALL_ABOVE:
                    limit = target + WALL_ABOVE          # back near the target: normal limit again
                    log("follow", p, raw, "back near the target: normal wall limit %.1f" % limit)
                hist.append((p, eq))
                recent = (recent + [eq])[-3:]
        else:
            if open_since is None:
                open_since = p
                log("follow", p, raw, "no wall")
            confirm = OPEN_CONFIRM_CLOSE if last_good < target - TOO_CLOSE else OPEN_CONFIRM
            if p - open_since >= confirm:
                stop(0.1)
                if seen_wall:
                    wall_end = open_since + US_AHEAD - WALL_END_LAG
                else:                                   # never saw a wall here: it ended on the grid line behind the sensor
                    wall_end = next_grid(open_since + US_AHEAD, half) - TILE
                log("wall-end", pos(), raw, "wall gone since %.1f (seen: %s) -> wall ended at %.1f"
                    % (open_since, seen_wall, wall_end))
                return ("open", pos(), wall_end)
            if last_good < target - TOO_CLOSE:
                corr = -MAX_CORR / 2                     # was too close: probably a lost echo, steer away
        if open_since is None and raw is not None and recent:
            while len(hist) > 2 and hist[-1][0] - hist[0][0] > SLOPE_WINDOW:
                hist.pop(0)
            slope = fit_slope(hist)
            if slope is not None and hist[-1][0] - hist[0][0] >= SLOPE_WINDOW / 2:
                sh = math.degrees(math.atan(slope))      # + = moving away from the wall (pointing left)
                if abs(sh) <= MAX_HEADING:
                    heading += SLOPE_BLEND * (sh - heading)
            d = sorted(recent)[len(recent) // 2]
            want = max(-MAX_APPROACH, min(MAX_APPROACH, -K_ANGLE * (d - target)))   # too far -> point toward it
            corr = KH * (heading - want)                 # + = turn right, toward the wall
            corr = max(-MAX_CORR, min(MAX_CORR, corr))
            log("follow", p, raw, "d %.1f heading %.1f want %.1f corr %.0f" % (d, heading, want, corr))
        nose = p + BODY_FRONT
        speed = SLOW_SPEED if next_grid(nose, half) - nose < SLOW_BEFORE else WALL_SPEED
        set_speeds(speed + corr, speed - corr)
        stall.update(speed)
        time.sleep(0.02)


half_frame = [False]
ahead_end = [0.0]
MAX_FALSE_ENDS = 3            # "wall ended" readings that turned out wrong (wall still there) before giving up                                   # grid of the street piece being mapped (for look_for_wall_ahead)


def look_for_wall_ahead(pos_now, wall_at):
    """
    After the right wall ended: drive straight on (no wall to follow) until the nose bumps a wall at
    wall_at (same frame), slowly over the last SLOW_BEFORE cm; give up END_SEARCH past it.
    Steers straight by heading (wheel encoders, replaced by the heading from each grid line), so a turn
    that came out crooked gets straightened instead of drifting into a side wall. A bump while still
    more than BUMP_MAX_ANGLE crooked is a side wall: stop instead of mapping a corner.
    Drifts TURN_OUTSIDE to the left on the way (a bump here means a right turn: start it away from the inside
    wall edge on the right).
    Returns the nose position at the bump, or None if there was no wall (end of street).
    """
    e0 = encoders()
    ref = [pos_now]
    lines = LineWatch()
    heading = 0.0                                      # deg, + = pointing left
    side = 0.0                                         # cm drifted left since the wall ended
    last_p = pos_now
    last_enc = encoders()
    stall = StallWatch()
    while True:
        check_time()
        p = ref[0] + travel_since(e0)
        nose = p + TOUCH_AHEAD
        side += math.sin(math.radians(heading)) * (p - last_p)
        last_p = p
        outside_done[0] = side
        if touched():
            stop(0.1)
            if abs(heading) > BUMP_MAX_ANGLE:
                raise Unexpected("bump while %.0f deg crooked (looking ahead): hit a side wall, not the wall ahead"
                                 % heading)
            return ref[0] + travel_since(e0) + TOUCH_AHEAD
        if nose >= wall_at + END_SEARCH:
            stop(0.1)
            ahead_end[0] = ref[0] + travel_since(e0)  # axle position where it gave up (for a false "end")
            return None
        l, r = encoders()
        heading += math.degrees(((r - last_enc[1]) - (l - last_enc[0])) * CM_PER_DEG / TRACK)
        last_enc = (l, r)
        ev = lines.update(p)
        if ev is not None:
            line_pos, line_heading = ev
            note = ""
            fix = line_fix(line_pos, half_frame[0])
            if fix is not None:
                ref[0] += fix
                note = "grid line at %.1f (looking ahead): position %+.1f cm" % (line_pos + LIGHT_AHEAD + fix, fix)
            else:
                note = "line at %.1f (looking ahead) off the grid: position kept" % (line_pos + LIGHT_AHEAD)
            if line_heading is not None and abs(line_heading) <= LINE_MAX_DEG:
                note += ", heading %.1f -> %.1f" % (heading, line_heading)
                heading = line_heading
            log("line", ref[0] + travel_since(e0), "", note)
        speed = SLOW_SPEED if nose > wall_at - SLOW_BEFORE else DRIVE_SPEED
        want = max(-OUTSIDE_MAX_DEG, min(OUTSIDE_MAX_DEG, 3.0 * (TURN_OUTSIDE - side)))
        if nose > wall_at - SLOW_BEFORE:
            want = 0.0                                 # square to the wall ahead for the bump
        corr = max(-MAX_CORR, min(MAX_CORR, KH * (heading - want)))   # + = turn right
        set_speeds(speed + corr, speed - corr)
        stall.update(speed)
        time.sleep(0.01)


last_drive = [0.0]            # cm driven so far in the last drive_straight (also when it raised)


OPEN_SPEED = 300              # deg/s, straight legs on open floor (to the entrance, back to the origin)
OPEN_ACCEL = 400.0            # deg/s per s, speeding up on open floor
OPEN_SLOW = 8.0               # cm before the end of a fast leg: down to SLOW_SPEED


def drive_straight(dist, half, speed=None, start=0.0):
    """Open floor (no wall to follow): drive dist cm straight ahead, steering by heading (wheel encoders,
    replaced by the heading from each grid line); grid lines also correct the distance. half: grid lines at
    (k + 1/2) tiles. start: where the axle is on that grid (in a street piece: its position in the piece frame;
    on open floor legs start on the grid, 0). A touch stops the robot (Unexpected). Returns the distance left."""
    top = speed or DRIVE_SPEED
    t0 = time.time()
    e0 = encoders()
    ref = [start]
    lines = LineWatch()
    heading = 0.0
    last_enc = encoders()
    stall = StallWatch()
    while True:
        check_time()
        p = ref[0] + travel_since(e0)
        last_drive[0] = p - start
        if touched():
            stop(0.1)
            last_drive[0] = ref[0] + travel_since(e0) - start
            raise Unexpected("touch on open floor at %.1f of %.1f cm: something in the way" % (p - start, dist))
        rem = dist - (p - start)
        if rem <= 0.3:
            stop(0.1)
            log("leg-end", p, "", "leg %.1f cm done, heading %.1f" % (dist, heading))
            return rem
        l, r = encoders()
        heading += math.degrees(((r - last_enc[1]) - (l - last_enc[0])) * CM_PER_DEG / TRACK)
        last_enc = (l, r)
        ev = lines.update(p)
        if ev is not None:
            line_pos, line_heading = ev
            fix = line_fix(line_pos, half)
            note = ("grid line at %.1f (open floor): position %+.1f cm" % (line_pos + LIGHT_AHEAD + fix, fix)
                    if fix is not None else "line at %.1f (open floor) off the grid: kept" % (line_pos + LIGHT_AHEAD))
            if fix is not None:
                ref[0] += fix
            if line_heading is not None and abs(line_heading) <= LINE_MAX_DEG:
                note += ", heading %.1f -> %.1f" % (heading, line_heading)
                heading = line_heading
            log("line", ref[0] + travel_since(e0), "", note)
        if rem < 6:
            speed = SLOW_SPEED
        elif top > DRIVE_SPEED and rem < OPEN_SLOW:
            speed = DRIVE_SPEED
        else:
            speed = min(top, SLOW_SPEED + OPEN_ACCEL * (time.time() - t0))
        cap = MAX_CORR * max(1.0, speed / DRIVE_SPEED)
        corr = max(-cap, min(cap, KH * heading))   # + = turn right
        set_speeds(speed + corr, speed - corr)
        stall.update(speed)
        time.sleep(0.01)


def sidestep_if_close(d, expect):
    """After a turn: if the right wall reads more than SIDESTEP_MIN closer than expect (wheels and motors stick
    out on that side), sidestep left: spin SIDESTEP_DEG left, forward, spin back. Returns (cm moved along the
    street, new right-wall reading)."""
    if not (d is None or (d <= WALL_MAX and d < expect - SIDESTEP_MIN)):
        return 0.0, d
    gap = expect - (d if d is not None else US_MIN) - 1.0     # a reading right after a turn is often low from
                                                              # the angle too: don't overshoot
    fwd = min(gap / math.sin(math.radians(SIDESTEP_DEG)), SIDESTEP_MAX)
    print(f"  right wall too close after the turn ({d} cm, want ~{expect:.1f}): sidestepping "
          f"{fwd * math.sin(math.radians(SIDESTEP_DEG)):.1f} cm left", flush=True)
    touched_s, turned = spin_tracked(SIDESTEP_DEG)
    went = 0.0
    if not touched_s:
        e0 = encoders()
        touched_s = wheels(fwd, fwd, SLOW_SPEED)              # stops on a touch
        went = travel_since(e0)
    if touched_s:                                             # something ahead: off it, then straighten up
        log("sidestep", 0, "", "touch during the sidestep: backing off %.1f" % TOUCH_BACKOFF)
        wheels(-TOUCH_BACKOFF, -TOUCH_BACKOFF, BACK_SPEED)
        went -= TOUCH_BACKOFF
    spin_tracked(-turned)
    moved = went * math.cos(math.radians(turned))
    d = us_median(5)
    log("sidestep", moved, d, "moved %.1f cm left, %.1f along" % (went * math.sin(math.radians(turned)), moved))
    return moved, d


# ---------- mapping ----------

def map_street(expected=None):
    """
    Map from the entrance (robot placed by hand). Returns (segments, points, status):
    points are the entrance, every corner middle and the exit, in cm in the street's own frame
    (entrance at (0, 0), street going +x); status "end", "timeout", "stuck" or "unexpected".
    """
    segments = []
    points = [(0.0, 0.0)]
    start = us_median(7)
    print(f"Start: right wall reads {start} cm (centred: {CENTRED:.1f})", flush=True)
    if start is None or not TARGET_RANGE[0] <= start <= TARGET_RANGE[1]:
        log("start", 0, start, "")
        print(f"Right wall reading {start} is not believable (expected {TARGET_RANGE[0]}-{TARGET_RANGE[1]} cm): "
              "is the robot in the street, next to the right wall? (Under ~3 cm: too far right.) Not mapping.",
              flush=True)
        return segments, points, "unexpected"
    target = (start + CENTRED) / 2                    # hand placement is easily 1 cm off: only half of it carries on
    log("start", 0, start, "target %.1f" % target)

    origin, h = (0.0, 0.0), 0                         # this piece's frame: origin, direction (0 +x, 1 +y, ...)
    dirs = [(1, 0), (0, 1), (-1, 0), (0, -1)]
    start_ref, half = 0.0, False
    first = None                                      # right-wall reading right after the last turn
    false_ends = 0

    def add(tiles, turn, measured):
        segments.append({"tiles": tiles, "length_cm": round(tiles * TILE, 1), "turn": turn,
                         "measured_cm": round(measured, 1)})

    def world(along):
        dx, dy = dirs[h]
        return (origin[0] + dx * along, origin[1] + dy * along)

    try:
        while len(segments) < MAX_SEGMENTS:
            half_frame[0] = half
            kind, p, where = follow_wall(start_ref, half, target, first)
            if kind == "bump" and not where[1]:
                kind, where = "bump-right", where[0]          # wall ahead, nothing on the right: right corner
            elif kind == "bump":
                where = where[0]
            if kind == "bump":
                wall = nearest_grid(where, half)              # the wall ahead is on a grid line
                corner_mid = wall - TILE / 2
                tiles = snap(corner_mid, not half)
                add(tiles, "left", corner_mid)
                points.append(world(tiles * TILE))
                print(f"Left turn: bump at {where:.1f} cm -> corner middle {tiles} tiles; "
                      f"backing up {bump_back(1):.1f} cm", flush=True)
                log("left-turn", p, "", "nose %.1f (grid line %.1f), corner middle %.1f" % (where, wall, corner_mid))
                wheels(-bump_back(1), -bump_back(1), BACK_SPEED)   # nose on the wall -> axle at the turn start
                lost = corner_turn(1, target)
                direction = 1
            else:
                if kind == "bump-right":
                    nose = where
                    print(f"Bump at {nose:.1f} cm with no wall on the right: right corner", flush=True)
                else:
                    g = nearest_grid(where, half)             # the right wall ends on a grid line
                    exp = expected[len(segments)] if expected and len(segments) < len(expected) else None
                    if exp is not None and false_ends < MAX_FALSE_ENDS:
                        # known map: the right wall ends half a tile before a right corner's middle, at the exit
                        # line for the end; never in a piece that ends with a left turn
                        want = exp["tiles"] * TILE - (TILE / 2 if exp["turn"] == "right" else 0.0)
                        if exp["turn"] == "left" or g < want - TILE / 2 + 1:
                            false_ends += 1
                            d = us_median(5)
                            log("false-end", p, d, "map: the right wall goes on to %.1f here (%s next): keep following"
                                % (want, exp["turn"]))
                            print(f"Right wall seemed to end at {where:.1f} cm, but the map says it goes on: "
                                  f"keep following", flush=True)
                            start_ref, first = p, d
                            continue
                    print(f"Right wall ended at {where:.1f} cm -> grid line {g / TILE:.1f} tiles; "
                          f"looking for a wall ahead", flush=True)
                    nose = look_for_wall_ahead(p, g + TILE)
                if nose is None:
                    d = us_median(5)                          # a real exit has nothing on the right either
                    if (d is None or d <= WALL_MAX) and false_ends < MAX_FALSE_ENDS:
                        false_ends += 1
                        log("false-end", ahead_end[0], d, "no wall ahead but a wall on the right: keep mapping")
                        print(f"No wall ahead but the right wall is there ({d} cm): not the end, keep mapping",
                              flush=True)
                        start_ref, first = ahead_end[0], d
                        continue
                    tiles = snap(g, half)
                    add(tiles, "end", g)
                    points.append(world(tiles * TILE))
                    log("end", 0, "", "no wall ahead: street ended at %.1f" % g)
                    print(f"No wall ahead: END of street at {tiles} tiles", flush=True)
                    return segments, points, "end"
                wall = nearest_grid(nose, half)
                if abs(nose - wall) > TOUCH_TOL:
                    raise Unexpected("bump at %.1f cm, %.1f cm from any grid line: not a street wall" % (nose, abs(nose - wall)))
                corner_mid = wall - TILE / 2
                tiles = snap(corner_mid, not half)
                add(tiles, "right", corner_mid)
                points.append(world(tiles * TILE))
                print(f"Right turn: bump at {nose:.1f} cm -> corner middle {tiles} tiles; "
                      f"backing up {bump_back(-1):.1f} cm", flush=True)
                log("right-turn", nose - TOUCH_AHEAD, "", "nose %.1f (grid line %.1f), corner middle %.1f" % (nose, wall, corner_mid))
                wheels(-bump_back(-1), -bump_back(-1), BACK_SPEED)
                lost = corner_turn(-1, target)
                direction = -1
                along_fix = max(outside_done[0], 0.0)     # drifted left = starts that much back along the new street
                log("right-turn", 0, "", "turn started %.1f cm left of centre" % outside_done[0])
            along, inside = corner_end(direction)
            if direction < 0:
                along -= along_fix
            if lost > 0.05:                               # a touch cut the turn's forward move short
                along -= lost
                log("after-turn", along, "", "turn cut short: starting %.1f cm back" % lost)
                print(f"  turn cut short: position set {lost:.1f} cm back", flush=True)
            expect = target + (inside if direction > 0 else -inside)   # left turns end toward the left
            d = us_median(5)                                  # a wall right after the turn must be near that
            log("after-turn", 0, d, "expect %.1f" % expect)
            if turn_touched[0] and d is not None and d <= WALL_MAX and d > expect + TURN_CHECK:
                log("after-turn", 0, d, "off-centre after a touch in the turn: the wall following brings it back")
                print(f"  off-centre after the touch ({d:.1f} cm): carrying on", flush=True)
            elif d is not None and d <= WALL_MAX and d > expect + TURN_CHECK:
                raise Unexpected("after the turn the right wall reads %.1f cm (expected ~%.1f): the turn went wrong"
                                 % (d, expect))
            if d is None:
                log("after-turn", 0, "", "too close to read: the wall following steers away")
            moved, d = sidestep_if_close(d, expect)
            along += moved
            origin = world(tiles * TILE)
            h = (h + direction) % 4
            start_ref, half = along, True
            first = d
    except Timeout:
        print("Time limit reached", flush=True)
        return segments, points, "timeout"
    except Stuck as e:
        stop(0.1)
        log("STUCK", 0, "", str(e))
        print(f"STUCK: {e}. Stopped.", flush=True)
        return segments, points, "stuck"
    except Unexpected as e:
        stop(0.1)
        log("UNEXPECTED", 0, "", str(e))
        print(f"STOPPED: {e}", flush=True)
        return segments, points, "unexpected"
    return segments, points, "timeout"
