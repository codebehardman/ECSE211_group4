#!/usr/bin/env python3
"""
ECSE 211 Phase 1 for the REBUILT robot: origin -> street entrance -> map the street -> back to the origin.
(Same as phase1.py, with turret_map11.py's mapping and the short body. phase1.py stays for the old body.)

    python3 phase11.py s1x s1y s2x s2y d1x d1y d2x d2y      (grid coordinates, e.g. 1 3 1 2 2 -1 3 -1)
    python3 phase11.py ... approach     test: origin -> entrance only, then measure how crooked / off-centre
                                       it is (turret only) and stop. No corrections, no mapping.

Start: wheel axle centred on (0, 0), facing +y, turret pointing straight ahead.
d1 / d2 (drop-off) are read but only used in Phase 2.

1. Entrance = middle of s1-s2; facing into the street, s1 is on the left.
2. Drive over open floor to the entrance (path planned on the grid, see plan()), ending with the
   axle on the s1-s2 line, centred, facing into the street. On the last stretch the sensor looks at
   the s1-side wall box and uses where it starts to correct the stop.
3. Map the street with turret_map11.py's mapping, keeping track of where
   each piece of street is on the grid.
4. Plan a path from the street exit back to (0, 0) around the street's wall boxes and drive it.

Moves outside the street: straight legs along the grid, 90 deg spins only where the whole spin
circle is clear of boxes and the map edge, and the corner manoeuvre (spin + arc, as in the street)
where the robot has only a one-tile corridor to turn in.
Prints the map in grid coordinates and saves phase11_map.json; every reading goes to phase11_log.csv.
Ctrl+C / pkill stops it cleanly (reset_brick in finally).
"""

import heapq
import json
import math
import signal
import sys
import time
from utils.brick import Motor, EV3UltrasonicSensor, reset_brick
import turret_map11 as tm

# ============================ SETTINGS ============================

MAP_X = (-1, 8)               # grid range (spec)
MAP_Y = (-1, 4)
BODY_FRONT = tm.BODY_FRONT    # cm, axle to the front tip (20)
BODY_BACK = tm.BODY_BACK      # cm, axle to the back (3)
BODY_HALF = tm.BODY_HALF      # cm, half the widest part (11, at the wheels); used for the whole body (safe side)
CLEAR = 2.0                   # cm, extra room kept from boxes and the map edge when planning
SPIN_R = max(math.hypot(BODY_FRONT, tm.NOSE_HALF), math.hypot(BODY_BACK, BODY_HALF)) + CLEAR
                                                    # circle the body sweeps in a spin (scoop tip corners) + room

TRAVEL_SPEED = 150            # deg/s, straight legs on open floor (300 was tried: the robot came out crooked twice)
TRAVEL_RAMP = 120.0           # wheel deg over which a travel leg slows down at its end
SPEED_UP = 400.0              # deg/s per s, how fast a travel leg speeds up
ENTRY_SPEED = 120             # deg/s, last stretch into the entrance (sensor watching the s1-side box)
ENTRY_FIX_MAX = 8.0           # cm, biggest correction believed from the entrance box
ENTRY_BOX_BAND = 6.0          # cm, the entrance box counts only if it reads within this of a centred side reading
APPROACH_SPIN = 90.0          # deg, spins on the way TO the entrance (old robot needed 86; rebuilt robot: untested)
TRAVEL_TRIM = 0.0             # open-floor legs: right wheel kept this fraction ahead (old robot needed 0.01 for a
                              # lean to the right; rebuilt robot: untested)
TOTAL_LIMIT = 230             # s, safety stop for the whole script (the phase target is 120 s)
CHECK_MIN_LEG = 30.0          # cm, legs on the way back at least this long get a position check first
CHECK_SIDE_MAX = 35.0         # cm, a box face beside the path is used if it is this close (pivot to face)
CHECK_AHEAD_MAX = 80.0        # cm, a box face straight ahead is used if it is this close (sensor to face)
CHECK_MAX_OFF = 8.0           # cm, bigger sideways / distance errors are not believed (bad reading)
CHECK_MAX_DEG = 15.0          # deg, bigger heading errors are not believed
CROOKED_MAX = 8.0             # deg, at the entrance: more crooked than this -> back out, turn, enter again
OFFCENTRE_MAX = 3.0           # cm, at the entrance: further off-centre than this -> back out, shift, enter again
ENTRANCE_FIXES = 2            # most corrections at the entrance (angle and/or centring)

# planner costs, seconds
SPIN_COST = 4.0
CORNER_COST = 9.0
BACK_FACTOR = 1.5             # backing up costs this much more than driving forward

# ==================================================================

T = tm.TILE
H = T / 2                                       # planning step: half a tile
DIRS = [(1, 0), (0, 1), (-1, 0), (0, -1)]       # +x, +y, -x, -y (index + 1 = turn left)
DIR_NAME = ["+x", "+y", "-x", "-y"]
TRAVEL_CMS = TRAVEL_SPEED * tm.CM_PER_DEG       # cm/s
last_entry = T                                  # cm driven on the last stretch into the entrance


def on_sigterm(signum, frame):
    raise KeyboardInterrupt


def fmt(v):
    """Grid coordinate for printing: 2.0 -> '2', 2.5 -> '2.5'."""
    v = round(v, 2)
    return str(int(v)) if v == int(v) else str(v)


def pt(p):
    return "(%s, %s)" % (fmt(p[0] / T), fmt(p[1] / T))


# ---------- geometry for planning (cm, grid frame) ----------

def tile_rect(t):
    i, j = t
    return (i * T, j * T, (i + 1) * T, (j + 1) * T)


def in_map_tile(t):
    return MAP_X[0] <= t[0] < MAP_X[1] and MAP_Y[0] <= t[1] < MAP_Y[1]


def tile_at(x, y):
    return (int(math.floor(x / T + 1e-9)), int(math.floor(y / T + 1e-9)))


def footprint(x, y, h):
    """Axis-aligned rectangle the body covers (+ CLEAR) with the axle at x, y facing DIRS[h]."""
    dx, dy = DIRS[h]
    f, b, w = BODY_FRONT + CLEAR, BODY_BACK + CLEAR, BODY_HALF + CLEAR
    if dx:
        xs = sorted((x - dx * b, x + dx * f))
        return (xs[0], y - w, xs[1], y + w)
    ys = sorted((y - dy * b, y + dy * f))
    return (x - w, ys[0], x + w, ys[1])


def overlap(a, b):
    return a[0] < b[2] - 0.01 and b[0] < a[2] - 0.01 and a[1] < b[3] - 0.01 and b[1] < a[3] - 0.01


def inside_map(r):
    return r[0] >= MAP_X[0] * T - 0.01 and r[2] <= MAP_X[1] * T + 0.01 and \
        r[1] >= MAP_Y[0] * T - 0.01 and r[3] <= MAP_Y[1] * T + 0.01


def foot_ok(x, y, h, boxes):
    r = footprint(x, y, h)
    return inside_map(r) and not any(overlap(r, tile_rect(b)) for b in boxes)


def spin_ok(x, y, boxes):
    """The whole circle the body sweeps in a spin is clear of boxes and inside the map."""
    if min(x - MAP_X[0] * T, MAP_X[1] * T - x, y - MAP_Y[0] * T, MAP_Y[1] * T - y) < SPIN_R:
        return False
    for b in boxes:
        x0, y0, x1, y1 = tile_rect(b)
        dx = max(x0 - x, 0.0, x - x1)
        dy = max(y0 - y, 0.0, y - y1)
        if math.hypot(dx, dy) < SPIN_R:
            return False
    return True


def tile_free(t, boxes):
    return in_map_tile(t) and t not in boxes


def plan(start, goal, goal_h, boxes):
    """
    Cheapest path (seconds) on a half-tile lattice. start = (X, Y, h) in half-tiles; goal = (X, Y).
    Moves: half a tile forward / back; spin 90 (only where spin_ok); corner manoeuvre (from the
    edge of a free tile, around its middle, out through the side: like the street corners).
    Returns a list of actions [("move", cm) / ("spin", +-1) / ("corner", +-1)] or None.
    """
    def ok(X, Y, h):
        return foot_ok(X * H, Y * H, h, boxes)

    if not ok(*start):
        return None
    dist = {start: 0.0}
    prev = {}
    q = [(0.0, start)]
    while q:
        c, s = heapq.heappop(q)
        if c > dist.get(s, 1e9):
            continue
        X, Y, h = s
        if (X, Y) == goal and (goal_h is None or h == goal_h):
            acts = []
            while s in prev:
                s, a = prev[s]
                acts.append(a)
            return merge(acts[::-1])
        dx, dy = DIRS[h]
        nxt = []
        for sg in (1, -1):
            n = (X + sg * dx, Y + sg * dy, h)
            if MAP_X[0] * 2 <= n[0] <= MAP_X[1] * 2 and MAP_Y[0] * 2 <= n[1] <= MAP_Y[1] * 2 and ok(*n):
                nxt.append((n, H / TRAVEL_CMS * (1 if sg > 0 else BACK_FACTOR), ("move", sg * H)))
        if spin_ok(X * H, Y * H, boxes):
            for t in (1, -1):
                nxt.append(((X, Y, (h + t) % 4), SPIN_COST, ("spin", t)))
        cX, cY = X + dx, Y + dy                                  # middle of the tile ahead
        if cX % 2 and cY % 2:
            ctile = ((cX - 1) // 2, (cY - 1) // 2)
            back = ((cX - 2 * dx - 1) // 2, (cY - 2 * dy - 1) // 2)
            for t in (1, -1):
                h2 = (h + t) % 4
                ex, ey = DIRS[h2]
                out = ((cX + 2 * ex - 1) // 2, (cY + 2 * ey - 1) // 2)
                n = (cX + ex, cY + ey, h2)
                if tile_free(ctile, boxes) and tile_free(back, boxes) and tile_free(out, boxes) and ok(*n):
                    nxt.append((n, CORNER_COST, ("corner", t)))
        for n, cost, a in nxt:
            nc = c + cost
            if nc < dist.get(n, 1e9):
                dist[n] = nc
                prev[n] = (s, a)
                heapq.heappush(q, (nc, n))
    return None


def merge(acts):
    out = []
    for a in acts:
        if a[0] == "move" and out and out[-1][0] == "move":
            out[-1] = ("move", out[-1][1] + a[1])
        else:
            out.append(a)
    return [a for a in out if not (a[0] == "move" and abs(a[1]) < 0.01)]


def describe(acts):
    s = []
    for a in acts:
        if a[0] == "move":
            s.append("%s %.1f cm" % ("forward" if a[1] > 0 else "back", abs(a[1])))
        elif a[0] == "spin":
            s.append("spin %s" % ("left" if a[1] > 0 else "right"))
        else:
            s.append("corner turn %s" % ("left" if a[1] > 0 else "right"))
    return ", ".join(s)


# ---------- driving outside the street ----------

def travel(dist, speed, watch=None):
    """
    Drive dist cm straight (negative = backwards), wheels kept together (drive_straight), speeding
    up gently and slowing down over the last TRAVEL_RAMP wheel deg. watch(travelled_cm) may return
    a new total distance (used once, at the entrance).
    """
    if abs(dist) < 0.3:
        return
    sg = 1 if dist > 0 else -1
    trim0 = tm.DRIVE_TRIM
    tm.DRIVE_TRIM = TRAVEL_TRIM
    try:
        _travel(dist, speed, watch, sg)
    finally:
        tm.DRIVE_TRIM = trim0


def _travel(dist, speed, watch, sg):
    target = abs(dist) / tm.CM_PER_DEG
    e0 = tm.encoders()
    t0 = time.time()
    stall = tm.StallWatch()                      # blocked wheels -> tm.Stuck: motors stop, script ends
    while time.time() - t0 < target / max(speed, 1) * 2.5 + 3:
        tm.check_time()
        l, r = tm.encoders()
        done = (abs(l - e0[0]) + abs(r - e0[1])) / 2
        if watch is not None:
            new = watch(done * tm.CM_PER_DEG)
            if new is not None:
                target = abs(new) / tm.CM_PER_DEG
                watch = None
        rem = target - done
        if rem <= 1.0:
            break
        v = min(speed, tm.MIN_SPEED + SPEED_UP * (time.time() - t0), speed * rem / TRAVEL_RAMP)
        v = max(tm.MIN_SPEED, v)
        tm.drive_straight(sg * v, e0)
        stall.update(v)
        time.sleep(0.01)
    tm.stop(0.15)


class Pose:
    def __init__(self, x, y, h):
        self.x, self.y, self.h = x, y, h

    def node(self):
        return (int(round(self.x / H)), int(round(self.y / H)), self.h)

    def __str__(self):
        return "%s facing %s" % (pt((self.x, self.y)), DIR_NAME[self.h])


def settle(max_wait=2.0):
    """Wait until both wheels have stopped turning (encoders steady for 0.3 s), like turn_calibrate.py."""
    last = tm.encoders()
    steady, t = 0.0, time.time()
    while steady < 0.3 and time.time() - t < max_wait:
        time.sleep(0.05)
        now = tm.encoders()
        steady = steady + 0.05 if now == last else 0.0
        last = now


def nearest_face(pose, boxes, side):
    """
    Distance from the sensor (turret pivot) to the nearest box face along a ray: side = 0 straight ahead,
    +1 to the left, -1 to the right. Only boxes that cover the ray with 2 cm to spare count (beam width).
    Returns the distance in cm or None.
    """
    dx, dy = DIRS[pose.h]
    lx, ly = DIRS[(pose.h + 1) % 4]
    sx = pose.x + dx * tm.US_AHEAD - lx * tm.US_RIGHT          # sensor: ahead of the axle, right of the centre line
    sy = pose.y + dy * tm.US_AHEAD - ly * tm.US_RIGHT
    if side == 0:
        ux, uy, vx, vy = dx, dy, lx, ly          # ray along u, beam width along v
    else:
        ux, uy, vx, vy = side * lx, side * ly, dx, dy
    best = None
    for b in boxes:
        x0, y0, x1, y1 = tile_rect(b)
        us = [(cx - sx) * ux + (cy - sy) * uy for cx, cy in ((x0, y0), (x1, y0), (x0, y1), (x1, y1))]
        vs = [(cx - sx) * vx + (cy - sy) * vy for cx, cy in ((x0, y0), (x1, y0), (x0, y1), (x1, y1))]
        if min(vs) <= -2.0 and max(vs) >= 2.0 and min(us) > 0:
            if best is None or min(us) < best:
                best = min(us)
    return best


def position_check(pose, leg, boxes):
    """
    Before a leg on the way back: use known wall boxes to find how far the robot really is from where
    it should be. A box face beside the path -> sweep it (heading + sideways error) -> spin back
    straight if a spin fits here, and S-curve back onto the line at the start of the leg. A box face
    straight ahead -> read it -> correct the leg length. Returns (cm already driven, corrected leg length).
    """
    done, h_err, off = 0.0, 0.0, 0.0
    for side in (1, -1):
        D = nearest_face(pose, boxes, side)
        if D is None or D > CHECK_SIDE_MAX:
            continue
        a0, d = tm.sweep_wall(90 * side)
        if a0 is None:
            tm.log("pos-check", 0, "", "", "side %+d: box expected at %.1f cm, not found" % (side, D))
            continue
        h = (90 - a0) if side > 0 else (-90 - a0)            # + = robot points left of the leg
        meas = d + tm.face
        o = (D - meas) if side > 0 else (meas - D)           # + = robot is left of the planned line
        tm.log("pos-check", 0, "", "", "side %+d: box at %.1f cm (expected %.1f), heading %+.1f deg -> %+.1f cm left"
               % (side, meas, D, h, o))
        if abs(h) <= CHECK_MAX_DEG and abs(o) <= CHECK_MAX_OFF:
            h_err, off = h, o
            print(f"  position check: {abs(o):.1f} cm {'left' if o > 0 else 'right'} of the path, "
                  f"heading {h:+.1f} deg (box {'left' if side > 0 else 'right'})", flush=True)
        break
    tm.turret_to(0)
    E = nearest_face(pose, boxes, 0)
    if E is not None and E <= CHECK_AHEAD_MAX and E > leg - 5:
        m = tm.us_median(5) + tm.face
        c = m - E                                            # + = the box is further: robot is further back
        tm.log("pos-check", 0, 0, m, "ahead: box at %.1f cm, expected %.1f -> leg %+.1f cm" % (m, E, c))
        if abs(c) <= CHECK_MAX_OFF:
            leg += c
            print(f"  position check: box ahead {m:.1f} cm (expected {E:.1f}) -> leg {c:+.1f} cm", flush=True)
    if abs(h_err) > 2.0 and spin_ok(pose.x, pose.y, boxes):
        tm.arc(0, -h_err, tm.TURN_SPEED)                     # spin back parallel to the leg
        settle()
        h_err = 0.0
    if abs(off) > tm.CENTRE_TOL or abs(h_err) > 0.7:
        e0 = tm.encoders()
        tm.straighten(h_err, off, lambda: 0.0, room=leg)     # S-curve back onto the line (<= 20 cm)
        done = tm.travel_since(e0)
    return done, leg


def execute(acts, pose, entry=None, spin_deg=90.0, boxes=None):
    """Drive the planned actions, updating pose (nominal). entry: (s1-side +-1) to watch the
    entrance box on the last stretch."""
    before = tm.CORNER_STOP
    along, inward = tm.corner_end()
    for k, a in enumerate(acts):
        tm.check_time()
        settle()
        e_a = tm.encoders()
        dx, dy = DIRS[pose.h]
        if a[0] == "move":
            d = a[1]
            if entry is not None and k == len(acts) - 1 and d >= 20:
                d = entry_stretch(d, pose)
            elif boxes is not None and d >= CHECK_MIN_LEG:
                done, leg = position_check(pose, d, boxes)
                travel(leg - done, TRAVEL_SPEED)
                d = leg
            else:
                travel(d, TRAVEL_SPEED if abs(d) > 10 else tm.APPROACH_SPEED)
            pose.x += dx * d
            pose.y += dy * d
        elif a[0] == "spin":
            tm.arc(0, spin_deg * a[1], tm.TURN_SPEED)
            pose.h = (pose.h + a[1]) % 4
        else:
            t = a[1]
            travel(H - before, tm.APPROACH_SPEED)
            tm.corner_turn(t)
            pose.x += dx * H
            pose.y += dy * H
            pose.h = (pose.h + t) % 4
            ex, ey = DIRS[pose.h]
            travel(H - along, tm.APPROACH_SPEED)
            # ("spin" style ends `inward` cm toward the inside of the turn: not tracked, see turret_map11.py)
            pose.x += ex * H
            pose.y += ey * H
        settle()
        e_b = tm.encoders()
        tm.log("travel", 0, "", "", "%s -> %s | wheel deg L %+d R %+d" % (describe([a]), pose, e_b[0] - e_a[0], e_b[1] - e_a[1]))
    return pose


def entry_stretch(d, pose):
    """
    Last stretch onto the entrance line, sensor looking LEFT (s1 side). The s1-side box starts at the
    entrance line: the beam first sees it about BEAM_LAG cm before the sensor gets there (sensor
    US_AHEAD cm ahead of the axle). Where that happens tells how far the line really is.
    Returns the distance really driven.
    """
    tm.turret_to(90)
    expect = d - tm.US_AHEAD - tm.BEAM_LAG          # travel at which the box should appear
    state = {"run": 0, "fix": None}

    def watch(done):
        raw = tm.us_raw()
        tm.log("entry", done, 90, raw)
        if tm.MIN_WALL <= raw and abs(raw - (T / 2 + tm.US_RIGHT - 2.6)) <= ENTRY_BOX_BAND:  # left, centred: ~17 cm
            state["run"] += 1
            if state["run"] == 3:
                seen = done
                corr = seen - expect
                if abs(corr) <= ENTRY_FIX_MAX:
                    state["fix"] = corr
                    tm.log("entry-fix", done, "", "", "box seen at %.1f cm, expected %.1f -> %+.1f cm" % (seen, expect, corr))
                    return d + corr
                tm.log("entry-fix", done, "", "", "box seen at %.1f cm, expected %.1f: too far off, ignored" % (seen, expect))
        else:
            state["run"] = 0
        return None

    travel(d, ENTRY_SPEED, watch)
    tm.turret_to(0)
    fix = state["fix"]
    global last_entry
    last_entry = d + (fix or 0.0)
    print("Entrance: s1-side box %s" % ("not seen, stopped by the wheels only" if fix is None else
                                       "seen, stop corrected by %+.1f cm" % fix), flush=True)
    return d + (fix or 0.0)


# ---------- street geometry on the grid ----------

def street_tiles(points):
    """Tiles the street passes through, from the list of path points (entrance, corners, exit)."""
    tiles = []
    for a, b in zip(points, points[1:]):
        L = math.hypot(b[0] - a[0], b[1] - a[1])
        if L < 1.0:
            continue
        n = int(L)
        for k in range(n + 1):
            s = min(max(k, 0.5), L - 0.5) / L
            t = tile_at(a[0] + (b[0] - a[0]) * s, a[1] + (b[1] - a[1]) * s)
            if t not in tiles:
                tiles.append(t)
    return tiles


def wall_boxes(street, entrance, h_in, exit_, h_out):
    """Boxes: every tile around the street (8 neighbours), except the rows just outside the
    entrance and the exit."""
    open_ = set()
    for p, h, sg in ((entrance, h_in, -1), (exit_, h_out, 1)):
        dx, dy = DIRS[h]
        c = (p[0] + sg * dx * H, p[1] + sg * dy * H)          # middle of the tile just outside
        for k in (-1, 0, 1):
            open_.add(tile_at(c[0] - dy * k * T, c[1] + dx * k * T))
    boxes = set()
    for (i, j) in street:
        for a in (-1, 0, 1):
            for b in (-1, 0, 1):
                t = (i + a, j + b)
                if t not in street and t not in open_ and in_map_tile(t):
                    boxes.add(t)
    return boxes


# ---------- checks ----------

def measure_entrance():
    """Turret only: sweep both side walls (how crooked), then read both sides with the corrected zero
    (how far off-centre). Returns (err_deg, offset_left_cm, l0, r0) or None if a wall is missing.
    err > 0: the robot points RIGHT of the street. offset > 0: the robot is LEFT of the centre."""
    al, dl = tm.sweep_wall(90)
    ar, dr = tm.sweep_wall(-90)
    if al is None or ar is None:
        tm.turret_to(0)
        print(f"Entrance: could not find both side walls (left {al}, right {ar})", flush=True)
        return None
    err = (al + ar) / 2
    zero0 = tm.turret_zero
    tm.turret_zero = zero0 + err
    l0 = tm.look(90, 0, "start-left", n=7)
    r0 = tm.look(-90, 0, "start-right", n=7)
    tm.turret_zero = zero0
    tm.turret_to(0)
    off = (r0 - l0) / 2 + tm.US_RIGHT                  # sensor is US_RIGHT right of the centre line
    tm.log("entrance", 0, "", "", "walls at %.1f / %.1f deg -> %.1f deg crooked; sides L %.1f R %.1f -> %.1f cm left of centre"
           % (al, ar, err, l0, r0, off))
    print(f"Entrance: {err:+.1f} deg crooked ({'pointing right' if err > 0 else 'pointing left'}), sides L {l0} "
          f"R {r0} -> {abs(off):.1f} cm {'left' if off > 0 else 'right'} of centre", flush=True)
    return err, off, l0, r0


def back_out_and_fix(err, off):
    """Back out the way it came (to the spot outside the entrance, where spins are safe), fix the
    angle (err deg) and/or the sideways offset (off cm, + = robot is left of centre), drive in again."""
    travel(-last_entry, tm.BACK_SPEED)
    settle()
    if abs(err) > CROOKED_MAX:
        print(f"  -> backed out {last_entry:.1f} cm, turning {abs(err):.1f} deg {'left' if err > 0 else 'right'}",
              flush=True)
        tm.arc(0, err, tm.TURN_SPEED)
    else:
        side = -1 if off > 0 else 1                     # turn toward the centre line
        print(f"  -> backed out {last_entry:.1f} cm, shifting {abs(off):.1f} cm {'right' if side < 0 else 'left'}",
              flush=True)
        tm.arc(0, 90 * side, tm.TURN_SPEED)
        settle()
        travel(abs(off), tm.APPROACH_SPEED)
        settle()
        tm.arc(0, -90 * side, tm.TURN_SPEED)
    settle()
    entry_stretch(T, None)
    settle()


def enter_straight():
    """
    At the entrance: measure how crooked and how far off-centre the robot is. Too crooked (first) or
    too far off-centre: back out, fix, drive in again (at most ENTRANCE_FIXES times).
    Returns (l0, r0) side readings to start mapping with, or None if it should not map.
    """
    fixes = 0
    while True:
        m = measure_entrance()
        if m is None:
            return None
        err, off, l0, r0 = m
        bad_angle, bad_centre = abs(err) > CROOKED_MAX, abs(off) > OFFCENTRE_MAX
        if not bad_angle and not bad_centre:
            tm.turret_zero += err
            return l0, r0
        if fixes >= ENTRANCE_FIXES:
            if bad_angle:
                print(f"Entrance: still {err:+.1f} deg crooked after {fixes} corrections: not mapping", flush=True)
                return None
            print(f"Entrance: still {abs(off):.1f} cm off-centre after {fixes} corrections: mapping anyway",
                  flush=True)
            tm.turret_zero += err
            return l0, r0
        fixes += 1
        back_out_and_fix(err, off)


def end_check(pos):
    """turret_map11.END_CHECK: both sides read open. A slow sweep of each side finds a wall at an angle
    if the robot is only crooked (the straight-across beam glanced off it). Returns (heading, offset) to
    straighten, or None for a real end."""
    tm.stop(0.1)
    al, dl = tm.sweep_wall(90)
    ar, dr = tm.sweep_wall(-90)
    tm.turret_to(0)
    if al is None and ar is None:
        tm.log("end-check", pos(), "", "", "no walls in the sweeps: real end")
        return None
    hs = []
    if al is not None:
        hs.append(90 - al)
    if ar is not None:
        hs.append(-90 - ar)
    h = sum(hs) / len(hs)
    if dl is not None and dr is not None:
        off = (dr - dl) / 2 + tm.US_RIGHT
    elif dl is not None:
        off = tm.offset_from(1, dl)
    else:
        off = tm.offset_from(-1, dr)
    tm.log("end-check", pos(), "", "", "walls at %s / %s deg: NOT the end, crooked %.1f deg, offset %.1f cm" % (al, ar, h, off))
    print(f"False end at {pos():.1f} cm: walls still there (crooked {h:+.1f} deg, offset {off:+.1f} cm) -> straighten",
          flush=True)
    return h, off


def map_problems(points):
    """Reasons the map can't be right (spec: the street stays on the 9 x 5 grid, one tile wide,
    never crossing itself), or [] if it looks possible."""
    probs = []
    for a, b in zip(points, points[1:]):
        if math.hypot(b[0] - a[0], b[1] - a[1]) < T / 2:
            probs.append("a piece of street shorter than half a tile ending at %s" % pt(b))
    seen = []
    for a, b in zip(points, points[1:]):
        for t in street_tiles([a, b]):
            if t in seen and not (seen and t == seen[-1]):
                probs.append("street crosses itself at (%d,%d)" % t)
            if t not in seen:
                seen.append(t)
    for t in seen:
        if not in_map_tile(t):
            probs.append("street square (%d,%d) is off the map" % t)
    return probs


# ---------- mapping (turret_map11.py's map_street, keeping track of the grid) ----------

def map_street_on_grid(entrance, h0, l0, r0):
    """Returns (segments, points, end_pose) or (segments, points, None) if it didn't finish."""
    segments = []
    points = [entrance]

    def add(tiles, turn_name, raw_cm):
        segments.append({"tiles": tiles, "length_cm": round(tiles * T, 1) if tiles is not None else None,
                         "turn": turn_name, "measured_cm": round(raw_cm, 1) if raw_cm is not None else None})

    print(f"Start: left {l0} cm, right {r0} cm", flush=True)
    if l0 >= tm.OPEN_SIDE or r0 >= tm.OPEN_SIDE:
        print("No street walls on both sides at the entrance: wrong place (check s1/s2). Not mapping.", flush=True)
        return segments, points, None
    tm.centre_ref = (l0 + r0) / 2
    tm.face = max(0.0, min(tm.FACE_MAX, T / 2 - tm.centre_ref))
    print(f"  -> centred reading {tm.centre_ref:.1f} cm, sensor face {tm.face:.1f} cm out from the pivot", flush=True)

    origin, h = entrance, h0                 # this street piece's frame: origin point, direction
    start_ref, from_corner = 0.0, False
    try:
        while len(segments) < tm.MAX_SEGMENTS:
            e_b = tm.encoders()
            res = tm.drive_segment(start_ref, half=from_corner)
            dx, dy = DIRS[h]
            if res[0] == "end":
                ex = res[1]
                pos_now = start_ref + tm.travel_since(e_b)
                tiles = tm.snap(ex, half=from_corner)
                add(tiles, "end", ex)
                exit_ = (origin[0] + dx * tiles * T, origin[1] + dy * tiles * T)
                points.append(exit_)
                print(f"End of street: exit at ~{ex:.1f} cm -> {tiles} tiles, exit {pt(exit_)}", flush=True)
                end = Pose(origin[0] + dx * pos_now, origin[1] + dy * pos_now, h)
                return segments, points, end
            _, corner_mid, left, right, dist_to_mid = res
            l_open, r_open = left > tm.OPEN_SIDE, right > tm.OPEN_SIDE
            tiles = tm.snap(corner_mid, half=not from_corner)
            corner = (origin[0] + dx * tiles * T, origin[1] + dy * tiles * T)
            if l_open == r_open:
                add(tiles, "unknown", corner_mid)
                points.append(corner)
                print(f"Wall ahead but sides left {left} / right {right}: can't tell the turn, stopping", flush=True)
                return segments, points, None
            direction = 1 if l_open else -1
            name = "left" if l_open else "right"
            add(tiles, name, corner_mid)
            points.append(corner)
            wall_d = right if l_open else left
            off_left = tm.offset_from(-direction, wall_d)
            out_off = -direction * off_left
            before = tm.CORNER_STOP
            print(f"{name} turn: corner middle {pt(corner)} ({tiles} tiles, measured {corner_mid:.1f} cm; "
                  f"sides L {left} R {right}); {out_off:+.1f} cm toward the outside -> {tm.CORNER_STYLE} turn "
                  f"from {before:.1f} cm before the middle", flush=True)
            tm.log("corner-plan", corner_mid - dist_to_mid, "", "",
                   "%s, out %.1f cm, %s turn from %.1f cm before (was %.1f)" % (name, out_off, tm.CORNER_STYLE, before, dist_to_mid))
            move = dist_to_mid - before
            if abs(move) > 0.5:
                tm.wheels(move, move, tm.APPROACH_SPEED)
            tm.corner_turn(direction)
            along, _inward = tm.corner_end()
            origin, h = corner, (h + direction) % 4
            start_ref, from_corner = along, True
    except tm.Stuck as e:
        tm.stop(0.1)
        tm.log("STUCK", 0, "", "", str(e))
        add(None, "stuck", None)
        print(f"STUCK: {e}. Stopped the motors.", flush=True)
    return segments, points, None


# ---------- main ----------

def parse_args(argv):
    if len(argv) not in (9, 10) or (len(argv) == 10 and argv[9] != "approach"):
        return None
    try:
        v = [float(a) for a in argv[1:9]]
    except ValueError:
        return None
    return (v[0], v[1]), (v[2], v[3]), (v[4], v[5]), (v[6], v[7])


def entrance_from(s1, s2):
    """Entrance middle (cm) and direction index into the street (s1 on the left)."""
    lx, ly = s1[0] - s2[0], s1[1] - s2[1]               # s2 -> s1 = the robot's left
    if abs(lx) + abs(ly) != 1 or (lx and ly):
        return None, None
    d = (ly, -lx)                                       # left turned 90 deg right = into the street
    h = DIRS.index((int(d[0]), int(d[1])))
    return ((s1[0] + s2[0]) / 2 * T, (s1[1] + s2[1]) / 2 * T), h


def main():
    args = parse_args(sys.argv)
    if args is None:
        print("usage: python3 phase11.py s1x s1y s2x s2y d1x d1y d2x d2y [approach]   (grid coordinates; no motors started)")
        return 2
    s1, s2, d1, d2 = args
    entrance, h0 = entrance_from(s1, s2)
    if entrance is None:
        print("s1 and s2 must be neighbouring grid points (one tile apart). No motors started.")
        return 2
    dx, dy = DIRS[h0]
    lx, ly = DIRS[(h0 + 1) % 4]
    first = (entrance[0] + dx * H, entrance[1] + dy * H)          # middle of the first street tile
    known = {tile_at(first[0] + lx * T, first[1] + ly * T), tile_at(first[0] - lx * T, first[1] - ly * T)}
    start = Pose(0.0, 0.0, 1)
    acts_in = plan(start.node(), (int(round(entrance[0] / H)), int(round(entrance[1] / H))), h0, known)
    print(f"s1 {s1}, s2 {s2} -> entrance {pt(entrance)}, street goes {DIR_NAME[h0]}; drop-off d1 {d1}, d2 {d2}",
          flush=True)
    if acts_in is None:
        print("No path from the origin to the entrance found. No motors started.")
        return 2
    print("Path to the entrance: " + describe(acts_in), flush=True)

    signal.signal(signal.SIGTERM, on_sigterm)
    tm.TIME_LIMIT = TOTAL_LIMIT
    tm.left_motor = Motor(tm.LEFT_MOTOR_PORT)
    tm.right_motor = Motor(tm.RIGHT_MOTOR_PORT)
    tm.turret = Motor(tm.TURRET_MOTOR_PORT)
    tm.us = EV3UltrasonicSensor(tm.US_SENSOR_PORT)
    tm.log_file = open("phase11_log.csv", "w")
    tm.log_file.write("time,phase,pos_cm,turret_cmd_deg,turret_actual_deg,reading_cm,note\n")
    tm.log_file.flush()
    t0 = time.time()
    tm.t_start = t0
    result = {"s1": s1, "s2": s2, "d1": d1, "d2": d2, "entrance": None, "segments": [], "points": []}
    try:
        tw = time.time()
        while tm.us.get_cm() is None and time.time() - tw < 5:
            time.sleep(0.1)
        tm.turret.reset_encoder()                   # turret must point straight ahead now
        tm.log("ready", 0, "", "", "sensor ready after %.1f s" % (time.time() - tw))

        # 1. origin -> entrance
        pose = execute(acts_in, start, entry=True, spin_deg=APPROACH_SPIN)
        t_in = time.time() - t0
        print(f"At the entrance after {t_in:.1f} s", flush=True)
        if len(sys.argv) == 10:                   # approach test: measure only, then stop
            settle()
            measure_entrance()
            print(f"Approach test done after {time.time() - t0:.1f} s. Stopped (no corrections, no mapping).",
                  flush=True)
            return 0
        sides = enter_straight()
        if sides is None:
            print("Stopped at the entrance.", flush=True)
            return 0

        # 2. map
        tm.END_CHECK = end_check
        segments, points, end = map_street_on_grid(entrance, h0, *sides)
        result.update(entrance=[entrance[0] / T, entrance[1] / T], segments=segments,
                      points=[[p[0] / T, p[1] / T] for p in points])
        t_map = time.time() - t0
        print("\n===== STREET MAP (grid coordinates) =====", flush=True)
        print(f"Entrance {pt(entrance)}, between s1 {s1} and s2 {s2}, going {DIR_NAME[h0]}", flush=True)
        for i, (s, p) in enumerate(zip(segments, points[1:]), 1):
            what = "exit" if s["turn"] == "end" else ("corner, turn " + s["turn"])
            print(f"{i}. {s['tiles']} tiles to {what} at {pt(p)} (measured {s['measured_cm']} cm)", flush=True)
        if end is not None:
            tiles = street_tiles(points)
            result["street_tiles"] = tiles
            print("Street squares (lower-left corners): " + " ".join("(%d,%d)" % t for t in tiles), flush=True)
        print(f"Mapping done at {t_map:.1f} s", flush=True)
        with open("phase11_map.json", "w") as f:
            json.dump(result, f, indent=2)
        if end is None:
            print("Street not finished: NOT driving back (position unknown). Stopped.", flush=True)
            return 0
        probs = map_problems(points)
        if probs:
            print("Map can't be right (" + "; ".join(probs) + "): NOT driving back. Stopped.", flush=True)
            return 0

        # 3. exit -> origin
        boxes = wall_boxes(street_tiles(points), entrance, h0, points[-1], end.h)
        snap_node = end.node()
        to_lattice = (snap_node[0] * H - end.x) * DIRS[end.h][0] + (snap_node[1] * H - end.y) * DIRS[end.h][1]
        acts_out = plan(snap_node, (0, 0), None, boxes)
        print(f"Robot at {end}; wall boxes: " + " ".join("(%d,%d)" % b for b in sorted(boxes)), flush=True)
        if acts_out is None:
            print("No path back to the origin found. Stopped.", flush=True)
            return 0
        acts_out = merge([("move", to_lattice)] + acts_out)
        print("Path back: " + describe(acts_out), flush=True)
        pose = execute(acts_out, end, boxes=boxes)
        print(f"\nBack at the origin: {pose}. Total {time.time() - t0:.1f} s "
              f"(entrance {t_in:.1f} s, mapping {t_map - t_in:.1f} s, back {time.time() - t0 - t_map:.1f} s)",
              flush=True)
    except tm.Timeout:
        print(f"Safety time limit ({TOTAL_LIMIT} s) reached. Stopped.", flush=True)
    except tm.Stuck as e:
        print(f"STUCK: {e}. Stopped the motors.", flush=True)
    except KeyboardInterrupt:
        print("Stopped.", flush=True)
    finally:
        try:
            tm.set_speeds(0, 0)
            tm.turret.set_dps(0)
        finally:
            reset_brick()
            tm.log_file.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
