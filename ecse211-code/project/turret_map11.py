#!/usr/bin/env python3
"""
ECSE 211 Phase 1 street mapping with the ultrasonic on a turret (motor C), for the REBUILT robot
(short body: axle to nose 20 cm, axle to back ~3 cm, 22 cm wide at the wheels, track 17 cm,
sensor 9.5 cm ahead of the axle). turret_map.py stays as it was for the old body.

Place the robot by hand at the street entrance: wheel axle on the entrance line,
centred, facing into the street, TURRET POINTING STRAIGHT AHEAD.

Along each straight piece of street (never stopping just to look):
  A. Drive FORWARD_STEP cm with the sensor looking ahead (stop early for a wall ahead).
  B. Swing the sensor to a side wall and keep driving SIDE_STEP cm while reading it:
     the change in distance gives the angle to the wall (heading fix), the distance
     gives how far off-centre we are (small S-curve back to the centre).
  C. If that side is open, look at the other side. Both open, confirmed = end of street.
     The exit is the grid line between the last wall seen and the first open reading;
     if two grid lines fit, back up just far enough to tell which.
Wall ahead: stop, look left and right, measure how far off-centre we are, pick the
stop CORNER_STOP cm before the corner-square middle and turn (corner_turn: spin, or spin-forward-spin).
Distances: wheel encoders, snapped to the tile grid. The sensor face sits ~2.4 cm out
from the turret pivot: measured at the start and added to every distance.

Output: prints the map, saves street_map_turret.json, logs every reading to
turret_map_log.csv. Ctrl+C or pkill stops it cleanly (reset_brick in finally).
"""

import json
import math
import signal
import sys
import time
from utils.brick import Motor, EV3UltrasonicSensor, reset_brick

# ============================ SETTINGS ============================

LEFT_MOTOR_PORT = "A"
RIGHT_MOTOR_PORT = "D"
TURRET_MOTOR_PORT = "C"
US_SENSOR_PORT = 2
MOTOR_DIRECTION = -1          # drive motors are mounted flipped
STRAIGHT_KP = 2.0             # deg/s per wheel-degree of error, keeping the encoder ratio while driving straight
STRAIGHT_MAX_CORR = 10.0      # deg/s, biggest correction
DRIVE_TRIM = 0.0             # right wheel kept this fraction ahead (was 0.0045 before the right wheel play was fixed)
TURRET_LEFT_SIGN = -1         # turret_test.py: encoder -90 saw the box on the LEFT (14.9 cm)
WHEEL_RADIUS = 2.10           # cm
TRACK = 17.0                  # cm, wheel centre to wheel centre (rebuilt robot)
# Spins in place: NOT MEASURED on the rebuilt robot (run turn_calibrate11.py spin 90 first).
# Starting guess: the old robot's 90 deg spin needed 11.23 cm of wheel travel = an effective track of 1.27 x its
# real 11.3 cm (skid of the long body). Same factor on 17 cm: 21.6 cm, no separate slip term.
SPIN_TRACK = 21.6             # cm, effective track for spins (TO CALIBRATE)
SPIN_SLIP = 0.0               # cm of wheel travel lost per spin (TO CALIBRATE)
SLIP_MIN_DEG = 30.0           # only spins at least this big get the slip allowance
ARC_TRACK = 17.0              # cm, effective track for arcs (S-curves): to be measured with turn_calibrate11.py arc
US_AHEAD = 9.5                # cm, turret pivot ahead of the axle (rebuilt robot: 9-10 cm)
US_RIGHT = 4.5                # cm, turret pivot RIGHT of the centre line (rebuilt robot). A centred robot reads
                              # 4.5 cm more on the left than on the right; the average of both is unaffected.
BODY_FRONT = 20.0             # cm, axle to the front tip (scoop)
BODY_BACK = 3.0               # cm, axle to the back (2-3 cm)
BODY_HALF = 11.0              # cm, half the widest part (22 cm, at the back wheels)
NOSE_HALF = 5.0               # cm, half the front (scoop, 10 cm wide)

TILE = 30.48

DRIVE_SPEED = 150             # deg/s (back to the first run's speed)
SIDE_SPEED = 80               # deg/s while the sensor looks sideways (first run's speed)
APPROACH_SPEED = 70           # deg/s, wall ahead close (first run's speed)
BACK_SPEED = 80               # deg/s, backing up to find the exit (first run's speed)
TURN_SPEED = 90               # deg/s, wheel speed in spins (first run's speed)
TURRET_SPEED = 300            # deg/s
TURRET_KP = 6                 # deg/s per deg of error, near the target
TURRET_MIN_SPEED = 40         # deg/s
TURRET_COAST = 0.05           # s, the turret keeps turning about this long after set_dps(0)
MIN_SPEED = 40                # deg/s, slowest wheel speed at the end of a precise move
WHEEL_RAMP = 60.0             # wheel deg over which precise moves slow down

FORWARD_STEP = 20.0           # cm driven with the sensor looking ahead
SIDE_STEP = 10.0              # cm driven with the sensor looking at a side wall
SLOW_AHEAD = 35.0             # cm (from the pivot), slow down when the wall ahead is this close
OPEN_SIDE = 30.0              # cm, side reading above this = no wall
SIDE_ROOM = 8.0               # cm, extra room ahead needed before looking sideways
BEAM_LAG = 4.0                # cm, the beam still sees a wall this far past its end
WALL_BAND = 11.0              # cm, a side reading counts as a wall only within this of the centred reading
MIN_WALL = 6.0                # cm, closer is impossible (sensor on the centre line; body narrower at the sensor)
WALL_RUN = 3                  # believable readings in a row before we count a wall
FACE_MAX = 5.0                # cm, largest believable sensor-face offset
SWEEP_HALF = 35.0             # deg, start-up sweep goes 90 +/- this on each side to find the walls
SWEEP_SPEED = 50              # deg/s, turret speed during the sweep
ZERO_MAX = 30.0               # deg, a turret zero error bigger than this is not believable

MAX_HEADING_FIX = 6.0         # deg, biggest heading correction per look
MIN_HEADING_FIX = 1.5         # deg, smaller errors are left alone (fixing them costs a stop)
BAD_ANGLE = 15.0              # deg, a wall angle bigger than this is a bad reading
CENTRE_TOL = 1.5              # cm, re-centre if further off than this
CENTRE_DIST = 25.0            # cm, length of the sideways S-curve
CENTRE_MAX_DEG = 8.0          # deg, steepest the S-curve may angle the robot
STRAIGHTEN_DIST = 20.0        # cm, length of the forward S-curve that fixes heading + centring together
STRAIGHTEN_MIN = 8.0          # cm, don't bother with less room than this
STRAIGHTEN_MAX_DEG = 10.0     # deg, most each half of the S-curve may turn (bigger errors: fixed over 2 looks)

# Corner turn for the short body. The axle stops CORNER_STOP cm before the corner-square middle, so the
# scoop tip (20.6 cm from the axle at its corner) clears the wall ahead while spinning:
#   CORNER_STOP >= 20.6 - 15.24 = 5.4 cm (+ CORNER_MARGIN).
# A plain 90 deg spin there leaves the axle CORNER_STOP cm toward the INSIDE of the new street, but the
# wheels (22 cm wide) only have 4.2 cm of room each side: driving on, the inside wheel rubs the inside
# corner box (checked for every stop distance). So the default turn is:
#   "shift": spin 90 - SHIFT_DEG, drive CORNER_STOP / sin(SHIFT_DEG) cm at that angle (lands exactly on the
#            new centre line), spin the last SHIFT_DEG. Worst clearance 1.6 cm with stop 7 / 20 deg.
#   "spin":  plain 90 deg spin (ends CORNER_STOP cm off-centre toward the inside: rubs when driving on).
CORNER_STYLE = "shift"        # "shift" or "spin"
CORNER_MARGIN = 1.6           # cm kept between the scoop and the wall ahead
CORNER_STOP = math.hypot(BODY_FRONT, NOSE_HALF) - TILE / 2 + CORNER_MARGIN   # = 7.0 cm
SHIFT_DEG = 20.0              # deg, angle of the short forward move in the "shift" turn
START_BEFORE = CORNER_STOP    # cm, where the robot stops before the corner middle

STUCK_DIST = 6.0              # cm: wheels moved this far but the wall ahead didn't get closer = stuck
STUCK_CHECKS = 3              # suspicions per street piece that get checked by sweeping before we give up
NOSE_GAP = BODY_FRONT - US_AHEAD   # cm from the turret pivot to the nose: a reading about this short = nose at the wall
STUCK_MAX_AHEAD = 30.0        # cm: ... only when something is this close ahead (a beam glancing off a side
                              #     wall further away also "doesn't get closer": that's not stuck)
STUCK_CHANGE = 1.5            # cm: ... "didn't get closer" means it changed less than this
STALL_TIME = 0.6              # s: a precise move whose wheels turn < STALL_FRACTION of the expected
STALL_FRACTION = 0.3          #    amount over this long is blocked (pushing into something)

TIME_LIMIT = 115              # s (from script start)
END_CHECK = None              # optional function(pos) -> (heading, offset) if a "street end" is really the robot
                              # being crooked (both sides read open), else None. Set by phase1.py; None = old behaviour
END_CHECK_MAX = 2             # end checks per street piece; after that an end is accepted
MAX_SEGMENTS = 10

# ==================================================================

HT = ARC_TRACK / 2            # (kept for reference; arc() picks the spin or arc track)
CM_PER_DEG = math.pi / 180 * WHEEL_RADIUS

left_motor = right_motor = turret = us = None
log_file = None
t_start = time.time()
centre_ref = TILE / 2         # side reading when centred (measured at the start)
face = 0.0                    # sensor face ahead of the pivot (measured at the start)
turret_zero = 0.0             # turret encoder angle that really points straight ahead (found at the start)


class Timeout(Exception):
    pass


class Stuck(Exception):
    pass


def on_sigterm(signum, frame):
    raise KeyboardInterrupt


def log(phase, pos, turret_deg, raw, note=""):
    try:
        actual = "%.0f" % (TURRET_LEFT_SIGN * turret.get_encoder() - turret_zero)
    except Exception:
        actual = ""
    log_file.write("%.2f,%s,%.1f,%s,%s,%s,%s\n" % (time.time() - t_start, phase, pos, turret_deg, actual, raw, note))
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


def drive_straight(speed, e_ref):
    """
    Drive forward at speed while keeping the RIGHT encoder ahead of the left by DRIVE_TRIM of the
    distance since e_ref (encoders at the start of this straight). set_dps only takes whole deg/s,
    so a 0.45% speed difference can't be commanded directly: this nudges the right wheel instead.
    """
    l, r = encoders()
    dl, dr = l - e_ref[0], r - e_ref[1]
    err = dl * (1 + DRIVE_TRIM) - dr                 # > 0: right wheel is behind where it should be
    corr = max(-STRAIGHT_MAX_CORR, min(STRAIGHT_MAX_CORR, STRAIGHT_KP * err))
    left_motor.set_dps(MOTOR_DIRECTION * speed)
    right_motor.set_dps(MOTOR_DIRECTION * (speed + corr))


class StallWatch:
    """
    Stall stop for continuous driving: over each STALL_TIME window the wheels must turn at least
    STALL_FRACTION of what the commanded speed asks for (same rule as wheels()), else raise Stuck.
    Pauses (stops to look) count at most 0.1 s, so they don't look like a stall.
    """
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
            if self.expect > 30 and done < STALL_FRACTION * self.expect * 0.5:   # same rule as wheels()
                stop(0.1)
                raise Stuck("wheels blocked while driving (%.0f of ~%.0f deg)" % (done, self.expect))
            self.reset()


def stop(pause=0.15):
    set_speeds(0, 0)
    time.sleep(pause)


def wheels(l_cm, r_cm, dps):
    """
    Move the wheels l_cm / r_cm (signed), faster wheel at dps, both in proportion.
    Software control (the brick's position control stopped 5-7 deg short in turret_test.py):
    slow down over the last WHEEL_RAMP wheel-degrees and stop within ~1 deg.
    """
    big = max(abs(l_cm), abs(r_cm))
    if big < 0.05:
        return
    stop(0.05)
    total = big / CM_PER_DEG
    kl, kr = l_cm / big, r_cm / big
    e0 = encoders()
    t0 = time.time()
    timeout = total / dps * 2 + 1.5
    win_t, win_done, win_expect = time.time(), 0.0, 0.0
    while time.time() - t0 < timeout:
        check_time()
        l, r = encoders()
        done = (abs(l - e0[0]) * abs(kl) + abs(r - e0[1]) * abs(kr)) / (kl * kl + kr * kr)
        rem = total - done
        if rem <= 1.0:
            break
        speed = max(MIN_SPEED, min(dps, dps * rem / WHEEL_RAMP))
        set_speeds(kl * speed, kr * speed)
        # stall check: over each STALL_TIME window, the wheels must turn a fair share of what we asked
        now = time.time()
        win_expect += speed * 0.005
        if now - win_t >= STALL_TIME:
            if (done - win_done) < STALL_FRACTION * win_expect * 0.5:   # (ramp + start-up allowance)
                stop(0.1)
                raise Stuck("wheels blocked during a precise move (%.0f of ~%.0f deg)" % (done - win_done, win_expect))
            win_t, win_done, win_expect = now, done, 0.0
        time.sleep(0.005)
    stop(0.1)


def arc(r_left, angle_deg, dps):
    """Rotate angle_deg (+ = left) about a point r_left cm left of the axle centre (0 = spin).
    Spins and arcs use their own measured effective track (they slip differently)."""
    a = math.radians(angle_deg)
    if r_left == 0:
        if angle_deg == 0:
            return
        travel = abs(a) * SPIN_TRACK / 2                 # per wheel
        if abs(angle_deg) >= SLIP_MIN_DEG:
            travel += SPIN_SLIP                          # + the slip a big spin loses
        s = 1 if a > 0 else -1
        wheels(-s * travel, s * travel, dps)
        return
    ht = ARC_TRACK / 2
    wheels(a * (r_left - ht), a * (r_left + ht), dps)


# ---------- ultrasonic + turret ----------

def us_raw():
    d = us.get_cm()
    return 255.0 if d is None or d <= 0 else d


def us_median(n=5):
    vals = []
    for _ in range(n):
        vals.append(us_raw())
        time.sleep(0.03)
    return sorted(vals)[n // 2]


def turret_to(angle):
    """0 = ahead, +90 = left, -90 = right. Software P control: slows down near the target."""
    target = TURRET_LEFT_SIGN * (angle + turret_zero)
    t0 = time.time()
    while time.time() - t0 < 2.0:
        err = target - turret.get_encoder()
        speed = max(TURRET_MIN_SPEED, min(TURRET_SPEED, abs(err) * TURRET_KP))
        if abs(err) <= max(1.5, speed * TURRET_COAST):   # stop early by how far it coasts
            break
        turret.set_dps(speed if err > 0 else -speed)
        time.sleep(0.005)
    turret.set_dps(0)
    time.sleep(0.06)


def sweep_wall(centre_angle):
    """
    Turn the turret slowly across centre_angle +/- SWEEP_HALF while reading, and find the
    direction where the side wall is closest (= pointing straight at it). Returns
    (angle of the closest reading, closest distance) or (None, None) if no wall was seen.
    """
    turret_to(centre_angle - SWEEP_HALF)
    pts = []
    target = centre_angle + SWEEP_HALF
    t0 = time.time()
    turret.set_dps(TURRET_LEFT_SIGN * SWEEP_SPEED)
    while time.time() - t0 < 2 * SWEEP_HALF / SWEEP_SPEED + 1.5:
        a = TURRET_LEFT_SIGN * turret.get_encoder() - turret_zero
        d = us_raw()
        log("sweep", 0, round(a, 1), d)
        if d < OPEN_SIDE:
            pts.append((a, d))
        if a >= target:
            break
        time.sleep(0.02)
    turret.set_dps(0)
    time.sleep(0.06)
    if len(pts) < 6:
        return None, None
    # A real beam is wide: the reading stays at the wall distance D while the wall's normal is inside
    # the beam (+/- w around the true direction a0), then rises like D / cos(angle off). Fit a0, w, D.
    best = None
    lo_a = min(a for a, _ in pts)
    hi_a = max(a for a, _ in pts)
    a0 = lo_a
    while a0 <= hi_a:
        for w in (0.0, 3.0, 6.0, 9.0, 12.0):
            preds = []
            for a, d in pts:
                off = max(0.0, abs(a - a0) - w)
                preds.append((1.0 / math.cos(math.radians(min(off, 60.0))), d))
            # best D for this a0, w (least squares): D = sum(k d) / sum(k k)
            D = sum(k * d for k, d in preds) / sum(k * k for k, _ in preds)
            err = sum((D * k - d) ** 2 for k, d in preds)
            if best is None or err < best[0]:
                best = (err, a0, D)
        a0 += 0.5
    _, a0, D = best
    if not (lo_a + 3 <= a0 <= hi_a - 3):
        return None, None                       # the closest direction is at the edge: not trusted
    return a0, D


def _solve3(A, b):
    """Solve a 3x3 linear system (Cramer's rule)."""
    def det(m):
        return (m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
                - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
                + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]))
    D = det(A)
    if abs(D) < 1e-9:
        raise ZeroDivisionError
    out = []
    for i in range(3):
        m = [row[:] for row in A]
        for r in range(3):
            m[r][i] = b[r]
        out.append(det(m) / D)
    return out


def look(angle, pos, phase, n=5):
    turret_to(angle)
    d = us_median(n)
    log(phase, pos, angle, d)
    return d


def is_wall(d):
    return d >= MIN_WALL and abs(d - centre_ref) <= WALL_BAND


def offset_from(side, d):
    """How far LEFT of the street centre the robot's centre line is (cm), from a side reading.
    centre_ref is the average of the left and right readings when centred; the sensor sits US_RIGHT cm
    right of the centre line, so a centred robot reads centre_ref + US_RIGHT left and centre_ref - US_RIGHT right."""
    return ((centre_ref - d) if side > 0 else (d - centre_ref)) + US_RIGHT


# ---------- corrections ----------

def fit_slope(pts):
    n = len(pts)
    if n < 4:
        return None
    ms = sum(p for p, _ in pts) / n
    md = sum(d for _, d in pts) / n
    var = sum((p - ms) ** 2 for p, _ in pts)
    if var < 1.0:
        return None
    return sum((p - ms) * (d - md) for p, d in pts) / var


def recentre(offset_left, pos):
    """S-curve toward the centre (at most ~1.7 cm per S-curve)."""
    shift = -offset_left
    if abs(shift) < CENTRE_TOL:
        return
    max_shift = CENTRE_DIST * math.radians(CENTRE_MAX_DEG) / 2
    shift = max(-max_shift, min(max_shift, shift))
    radius = CENTRE_DIST ** 2 / (4 * abs(shift))
    ang = math.degrees(CENTRE_DIST / 2 / radius)
    s = 1 if shift > 0 else -1
    log("recentre", pos, "", "", "shift %.1f cm" % shift)
    arc(s * radius, s * ang, DRIVE_SPEED)
    arc(-s * radius, -s * ang, DRIVE_SPEED)


def straighten(heading_err, offset_left, pos, room):
    """
    One forward S-curve (both wheels always forward, so no spin slip) that turns the robot back
    toward the street centre and ends parallel to the street, as far as STRAIGHTEN_MAX_DEG allows.
    heading_err: robot heading vs the street, deg (+ = pointing left of the street direction).
    offset_left: cm left of the centre. room: cm we may drive before reaching the corner stop.
    """
    L = min(STRAIGHTEN_DIST, room)
    if L < STRAIGHTEN_MIN:
        log("straighten", pos(), "", "", "no room (%.1f cm)" % room)
        return
    h = math.radians(heading_err)
    y = offset_left
    if abs(heading_err) < 0.7 and abs(y) < CENTRE_TOL:
        return
    # small-angle plan over two halves of length L/2: end parallel (th1 + th2 = -h) and centred
    lim = math.radians(STRAIGHTEN_MAX_DEG)
    h = max(-lim, min(lim, h))                 # (a bigger heading error gets fixed over two looks)
    th1 = -2 * y / L - 1.5 * h
    # ending parallel matters most: th1 + th2 must cancel the heading error, so only the
    # centring part is limited (both halves stay within +/- lim)
    lo1 = max(-lim, -h - lim)
    hi1 = min(lim, -h + lim)
    th1 = max(lo1, min(hi1, th1))
    th2 = -h - th1
    log("straighten", pos(), "", "", "heading %.1f deg, offset %.1f cm -> turns %.1f / %.1f deg over %.0f cm"
        % (heading_err, y, math.degrees(th1), math.degrees(th2), L))
    for th in (th1, th2):
        if abs(th) < math.radians(0.3):
            wheels(L / 2, L / 2, DRIVE_SPEED)
        else:
            r = (L / 2) / abs(th)
            arc(r if th > 0 else -r, math.degrees(th), DRIVE_SPEED)


def check_stuck(pos):
    """
    "Moving but the reading ahead doesn't change": either the nose is pushing on a wall, or the robot
    is angled and the beam slides along a side wall. Stop and look: nose at a wall straight ahead =
    stuck. Otherwise sweep both side walls to measure the heading and offset, and return them.
    """
    stop(0.1)
    d0 = look(0, pos(), "stuck-check-ahead", n=5)
    if d0 + face <= NOSE_GAP + 3:
        return "stuck", None, None, d0
    al, dl = sweep_wall(90)
    ar, dr = sweep_wall(-90)
    turret_to(0)
    hs = []
    if al is not None:
        hs.append(90 - al)              # left wall's normal is at 90 - heading
    if ar is not None:
        hs.append(-90 - ar)             # right wall's normal is at -90 - heading
    h = sum(hs) / len(hs) if hs else 0.0
    if dl is not None and dr is not None:
        off = (dr - dl) / 2 + US_RIGHT  # sensor is US_RIGHT right of the centre line
    elif dl is not None:
        off = offset_from(1, dl)
    elif dr is not None:
        off = offset_from(-1, dr)
    else:
        off = 0.0
    log("stuck-check", pos(), "", "", "not stuck: ahead %.1f, walls at %s / %s deg -> heading %.1f deg, offset %.1f cm"
        % (d0, al, ar, h, off))
    return "angled", h, off, d0


# ---------- grid ----------

def grid_lines(lo, hi, half):
    """Grid positions (cm, in this street piece's frame) between lo and hi."""
    out = []
    for k in range(0, 20):
        c = (k + (0.5 if half else 0.0)) * TILE
        if lo <= c <= hi:
            out.append(c)
    return out


def locate_exit(pos, side, lo, hi, half):
    """
    The street ended: the exit is a grid line between lo (last wall seen, sensor position)
    and hi (first open reading). If more than one grid line fits, back up just far enough
    to check the side wall right before the furthest one. Returns the exit position (cm).
    """
    lo_ = (hi - 2 * TILE) if lo is None else lo - 3
    cands = grid_lines(lo_, hi + 3, half)
    if not cands:
        return hi - BEAM_LAG
    while len(cands) > 1:
        c = cands[-1]
        # put the sensor 6 cm before this grid line: a wall there means the street goes on to it
        back = (pos() + US_AHEAD) - (c - 6.0)
        if back > 0:
            wheels(-back, -back, BACK_SPEED)
        d = look(90 * side, pos(), "exit-check", n=5)
        if is_wall(d):
            return c
        cands.pop()
    return cands[0]


# ---------- corner turn ----------

def shift_dist():
    """Forward move of the "shift" turn: CORNER_STOP sideways at SHIFT_DEG off the new street."""
    return CORNER_STOP / math.sin(math.radians(SHIFT_DEG))


def corner_end():
    """Where the turn leaves the axle, starting CORNER_STOP before the corner middle:
    (cm past the corner middle along the new street, cm toward the inside of the corner)."""
    if CORNER_STYLE == "spin":
        return 0.0, CORNER_STOP
    return shift_dist() * math.cos(math.radians(SHIFT_DEG)), 0.0


def corner_turn(direction):
    """Turn 90 deg around the corner from CORNER_STOP before its middle. direction: +1 = left, -1 = right."""
    if CORNER_STYLE == "spin":
        arc(0, direction * 90, TURN_SPEED)
        return
    arc(0, direction * (90 - SHIFT_DEG), TURN_SPEED)
    d = shift_dist()
    wheels(d, d, APPROACH_SPEED)
    arc(0, direction * SHIFT_DEG, TURN_SPEED)


# ---------- one straight piece ----------

def drive_segment(start_ref, half):
    """
    start_ref: where the axle is at the start, in cm along this street piece
      (0 = on the entrance line; after a corner: cm past the corner-tile middle).
    half: the grid lines in this frame are at (k + 1/2) tiles (True after a corner).
    Returns ("corner", corner_mid, left, right, dist_to_mid) or ("end", exit_pos).
    """
    e0 = encoders()
    pos = lambda: start_ref + travel_since(e0)
    prefer = 1                    # side to look at first: +1 left, -1 right
    last_wall, last_wall_side = None, 1
    stop_rd = (TILE / 2 + START_BEFORE - US_AHEAD) - face   # ahead reading at the corner stop
    checks = 0                    # stuck suspicions checked in this street piece
    end_checks = 0                # END_CHECK calls in this street piece
    turret_to(0)
    while True:
        check_time()
        # --- A: drive with the sensor looking ahead ---
        a0 = encoders()
        recent = []
        watch = []                                     # (pos, ahead) to spot "moving but not getting closer"
        stall = StallWatch()
        while travel_since(a0) < FORWARD_STEP:
            check_time()
            raw = us_raw()
            recent = (recent + [raw])[-3:]
            log("ahead", pos(), 0, raw)
            ahead = sorted(recent)[len(recent) // 2]
            if ahead < STUCK_MAX_AHEAD:                 # only when we could really be pushing on something
                watch.append((pos(), ahead))
                while len(watch) > 1 and watch[-1][0] - watch[0][0] > STUCK_DIST:
                    p0, a0_ = watch.pop(0)
                    moved = watch[-1][0] - p0
                    if abs(ahead - a0_) < STUCK_CHANGE:
                        checks += 1
                        what, h, off, d0 = check_stuck(pos)
                        if what == "stuck" or checks > STUCK_CHECKS:
                            stop(0.1)
                            raise Stuck("wheels moved %.1f cm but the wall ahead stayed at %.1f cm (check: %s)"
                                        % (moved, ahead, what))
                        straighten(h, off, pos, room=d0 - stop_rd - 4)
                        watch = []
                        break
            else:
                watch = []
            speed = APPROACH_SPEED if ahead < SLOW_AHEAD - face else DRIVE_SPEED
            drive_straight(speed, a0)
            stall.update(speed)
            if raw < stop_rd + 1.5:
                d = us_median(3)                       # double-check while still rolling slowly
                log("ahead-check", pos(), 0, d)
                if d > stop_rd + 1.5:
                    continue
                stop()
                d = us_median(5)
                log("ahead-final", pos(), 0, d)
                if d > stop_rd + 3:
                    continue                          # false alarm: drive on normally
                left = look(90, pos(), "corner-left")
                right = look(-90, pos(), "corner-right")
                if (left > OPEN_SIDE) == (right > OPEN_SIDE):
                    left = look(90, pos(), "corner-left2")
                    right = look(-90, pos(), "corner-right2")
                turret_to(0)
                dist_to_mid = d + face + US_AHEAD - TILE / 2    # axle to the corner-tile middle
                if left > OPEN_SIDE and right > OPEN_SIDE:
                    # something ahead but no walls beside us: the street already ended
                    ex = locate_exit(pos, last_wall_side, last_wall, pos() + US_AHEAD, half)
                    log("end", pos(), "", "", "wall ahead, both sides open; exit %.1f" % ex)
                    return ("end", ex)
                return ("corner", pos() + dist_to_mid, left, right, dist_to_mid)
            time.sleep(0.02)
        ahead = sorted(recent)[len(recent) // 2] if recent else 255.0

        # --- B: look sideways while moving, if there is room ahead ---
        if ahead + face < SIDE_STEP + (stop_rd + face) + SIDE_ROOM + 6:
            continue                                  # corner coming: keep watching ahead
        side = prefer
        b0 = encoders()
        drive_straight(SIDE_SPEED, b0)
        turret_to(90 * side)
        pts, first_open, run, recent = [], None, 0, []
        stall = StallWatch()
        while travel_since(b0) < SIDE_STEP:
            check_time()
            drive_straight(SIDE_SPEED, b0)
            stall.update(SIDE_SPEED)
            raw = us_raw()
            recent = (recent + [raw])[-3:]
            d = sorted(recent)[len(recent) // 2]      # running median of 3
            p = pos() + US_AHEAD
            log("side", pos(), 90 * side, raw, "median %.1f" % d)
            if is_wall(d):
                run += 1
                if run >= WALL_RUN:
                    pts.append((p, d))
                    last_wall, last_wall_side = p, side
                    first_open = None
            else:
                run = 0
                if d > OPEN_SIDE and first_open is None:
                    first_open = p
            time.sleep(0.02)
        end_d = sorted(recent)[len(recent) // 2] if recent else 255.0

        if end_d > OPEN_SIDE:
            other = look(-90 * side, pos(), "other-side", n=3)
            if other > OPEN_SIDE:
                stop()
                a = look(90, pos(), "confirm-left", n=7)
                b = look(-90, pos(), "confirm-right", n=7)
                if a > OPEN_SIDE and b > OPEN_SIDE and END_CHECK is not None and end_checks < END_CHECK_MAX:
                    end_checks += 1
                    chk = END_CHECK(pos)
                    if chk is not None:               # walls are there, the robot is just crooked: straighten
                        h_, off_ = chk
                        turret_to(0)
                        straighten(h_, off_, pos, room=us_median(3) - stop_rd - 4)
                        continue
                if a > OPEN_SIDE and b > OPEN_SIDE:
                    hi = first_open if first_open is not None else pos() + US_AHEAD
                    ex = locate_exit(pos, last_wall_side, last_wall, hi, half)
                    turret_to(0)
                    log("end", pos(), "", "", "exit %.1f (last wall %s, first open %.1f)" % (ex, last_wall, hi))
                    return ("end", ex)
                other = b if side > 0 else a
            prefer = -side
            off = offset_from(-side, other)
            log("offset", pos(), "", "", "%.1f cm (other side)" % off)
            turret_to(0)
            straighten(0.0, off, pos, room=us_median(3) - stop_rd - 4)
            continue

        # wall on this side: heading from the slope, offset from the distance
        slope = fit_slope(pts)
        heading = 0.0
        if slope is not None:
            heading = -side * math.degrees(math.atan(slope))   # + = robot points left of the street
            if abs(heading) >= BAD_ANGLE:
                heading = 0.0                                  # not believable
        off = offset_from(side, end_d)
        log("offset", pos(), "", "", "%.1f cm, heading %.1f deg" % (off, heading))
        turret_to(0)
        ahead = us_median(3)
        log("ahead-room", pos(), 0, ahead)
        straighten(heading, off, pos, room=ahead - stop_rd - 4)


# ---------- mapping ----------

def snap(value, half):
    t = value / TILE
    return (round(t - 0.5) + 0.5) if half else float(round(t))


def map_street():
    global centre_ref, face
    segments = []

    def add(tiles, turn_name, raw_cm):
        segments.append({"tiles": tiles, "length_cm": round(tiles * TILE, 1), "turn": turn_name,
                         "measured_cm": round(raw_cm, 1)})
        with open("street_map_turret.json", "w") as f:
            json.dump(segments, f, indent=2)

    # find straight ahead: sweep across each side wall; the walls are exactly opposite each
    # other, so halfway between the two closest-reading directions is straight ahead
    global turret_zero
    al, dl = sweep_wall(90)
    ar, dr = sweep_wall(-90)
    if al is not None and ar is not None:
        err = (al + ar) / 2               # how far the turret's "0" is from really straight ahead
        if abs(err) <= ZERO_MAX:
            turret_zero += err
            log("turret-zero", 0, "", "", "walls at %.1f / %.1f deg -> straight ahead was %.1f deg off"
                % (al, ar, err))
            print(f"Turret zero: walls found at {al:+.1f} / {ar:+.1f} deg -> corrected by {err:+.1f} deg",
                  flush=True)
        else:
            print(f"Turret zero: sweep says {err:+.1f} deg off, too big to believe, not corrected", flush=True)
    else:
        print("Turret zero: could not see both side walls, not corrected (is the robot in the street?)",
              flush=True)
    # the robot is centred by hand: the average side reading = "centred", and the
    # difference from a true half-street (15.24 cm) is how far the sensor face sits out
    l0 = look(90, 0, "start-left", n=7)
    r0 = look(-90, 0, "start-right", n=7)
    turret_to(0)
    if l0 < OPEN_SIDE and r0 < OPEN_SIDE:
        centre_ref = (l0 + r0) / 2
        face = max(0.0, min(FACE_MAX, TILE / 2 - centre_ref))
    print(f"Start: left {l0} cm, right {r0} cm -> centred reading {centre_ref:.1f} cm, "
          f"sensor face {face:.1f} cm out from the pivot", flush=True)

    start_ref, from_corner = 0.0, False
    try:
        while len(segments) < MAX_SEGMENTS:
            res = drive_segment(start_ref, half=from_corner)
            if res[0] == "end":
                ex = res[1]
                tiles = snap(ex, half=from_corner)
                add(tiles, "end", ex)
                print(f"End of street: exit at ~{ex:.1f} cm -> {tiles} tiles", flush=True)
                break
            _, corner_mid, left, right, dist_to_mid = res
            l_open, r_open = left > OPEN_SIDE, right > OPEN_SIDE
            if l_open == r_open:
                add(snap(corner_mid, half=not from_corner), "unknown", corner_mid)
                print(f"Wall ahead but sides left {left} / right {right}: can't tell the turn, stopping",
                      flush=True)
                break
            direction = 1 if l_open else -1
            name = "left" if l_open else "right"
            tiles = snap(corner_mid, half=not from_corner)
            add(tiles, name, corner_mid)
            # how far off-centre, toward the outside of the turn (the wall side is the outside)
            wall_d = right if l_open else left
            off_left = offset_from(-direction, wall_d)
            out_off = -direction * off_left
            before = CORNER_STOP
            print(f"{name} turn: corner middle at ~{corner_mid:.1f} cm -> {tiles} tiles "
                  f"(sides L {left} R {right}); {out_off:+.1f} cm toward the outside -> "
                  f"{CORNER_STYLE} turn from {before:.1f} cm before the middle", flush=True)
            log("corner-plan", corner_mid - dist_to_mid, "", "",
                "%s, out %.1f cm, %s turn from %.1f cm before (was %.1f)" % (name, out_off, CORNER_STYLE, before, dist_to_mid))
            move = dist_to_mid - before
            if abs(move) > 0.5:
                wheels(move, move, APPROACH_SPEED)
            corner_turn(direction)
            along, _inward = corner_end()
            start_ref, from_corner = along, True
    except Timeout:
        segments.append({"tiles": None, "length_cm": None, "turn": "timeout"})
        with open("street_map_turret.json", "w") as f:
            json.dump(segments, f, indent=2)
        print("Time limit reached", flush=True)
    except Stuck as e:
        stop(0.1)
        log("STUCK", 0, "", "", str(e))
        segments.append({"tiles": None, "length_cm": None, "turn": "stuck"})
        with open("street_map_turret.json", "w") as f:
            json.dump(segments, f, indent=2)
        print(f"STUCK: {e}. Stopped the motors.", flush=True)
    return segments


def main():
    global left_motor, right_motor, turret, us, log_file
    if TURRET_LEFT_SIGN not in (1, -1):
        print("Set TURRET_LEFT_SIGN (+1 or -1) from turret_test.py first. No motors started.")
        return 2
    signal.signal(signal.SIGTERM, on_sigterm)
    left_motor = Motor(LEFT_MOTOR_PORT)
    right_motor = Motor(RIGHT_MOTOR_PORT)
    turret = Motor(TURRET_MOTOR_PORT)
    us = EV3UltrasonicSensor(US_SENSOR_PORT)
    log_file = open("turret_map_log.csv", "w")
    log_file.write("time,phase,pos_cm,turret_cmd_deg,turret_actual_deg,reading_cm,note\n")
    log_file.flush()
    try:
        t0 = time.time()
        while us.get_cm() is None and time.time() - t0 < 5:
            time.sleep(0.1)
        log("ready", 0, "", "", "sensor ready after %.1f s" % (time.time() - t0))
        turret.reset_encoder()                    # turret must point straight ahead at the start
        segments = map_street()
        print("\n===== STREET MAP =====", flush=True)
        for i, s in enumerate(segments, 1):
            print(f"{i}. {s['tiles']} tiles ({s['length_cm']} cm, measured {s.get('measured_cm')}), "
                  f"then {s['turn']}", flush=True)
        print(f"Robot stopped at {time.time() - t_start:.1f} s after the script started. "
              f"Saved street_map_turret.json, turret_map_log.csv", flush=True)
    except KeyboardInterrupt:
        print("Stopped.", flush=True)
    finally:
        try:
            set_speeds(0, 0)
            turret.set_dps(0)
        finally:
            reset_brick()
            log_file.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
