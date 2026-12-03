"""
Virtual robot + street for the mapping simulator.

Units: cm, seconds, degrees for motors, radians for heading.
Coordinates: x right, y up, heading 0 = +x, counter-clockwise positive.
"""

import math
import random

TILE = 30.48

# --- robot (matches street_map_command.py; body size is an ASSUMPTION, see report) ---
WHEEL_RADIUS = 2.10
TRACK = 11.3
MOTOR_DIRECTION = -1          # motors mounted flipped: negative dps drives forward
LEFT_PORT, RIGHT_PORT = "A", "D"
AXLE_TO_FRONT = 24.5          # body outline, relative to the wheel axle centre (measured)
AXLE_TO_REAR = 4.5            # drive wheels are at the back, paddle wheel at the front
HALF_WIDTH = 9.5             # width 19 cm (measured; corrected from 15)
SENSOR_POS = (9.0, -3.0)      # (ahead, left) of the axle centre: 9 ahead, 3 right (measured)
SENSOR_DIR = math.radians(-45)

# --- sensor model ---
US_MAX = 255.0
ECHO_MAX_INCIDENCE = math.radians(50)   # beyond this from straight-on, the echo is lost
JUNK_RATE = 0.08
WARMUP_NONE_READS = 3
US_NOISE = 0.3                # cm, gaussian

# --- motor model ---
MOTOR_TAU = 0.08              # s, how fast a motor reaches its commanded speed
WHEEL_MISMATCH = 0.01         # +/- fraction, per wheel, per seed

# --- wall check ---
NEAR_WALL = 5.0               # cm, flag the body getting this close
DT = 0.002
CHECK_EVERY = 0.02
SIM_ABORT = 400.0             # s, hard stop if the script never ends


class SimAbort(Exception):
    pass


# --- turret design (ultrasonic on a motor) + floor light sensors ---
TURRET_PORT = "C"
TURRET_SENSOR_POS = (13.0, 0.0)      # measured: pivot 13 cm ahead of the axle, centre line
LIGHT_SENSORS = {3: (5.0, 5.0), 4: (5.0, -5.0)}   # port -> (ahead, left). ASSUMED: ports from probe, position guessed
LINE_HALF_WIDTH = 0.5                # cm, grid lines are ~1 cm wide
LIGHT_WOOD, LIGHT_LINE, LIGHT_NOISE = 400.0, 300.0, 6.0


class World:
    def __init__(self, boxes, start_pose, seed, design="45"):
        self.design = design
        if design == "turret":
            self.sensor_pos, self.sensor_dir, self.turret_port = TURRET_SENSOR_POS, 0.0, TURRET_PORT
        else:
            self.sensor_pos, self.sensor_dir, self.turret_port = SENSOR_POS, SENSOR_DIR, None
        self.rng = random.Random(seed)
        self.boxes = boxes                       # list of (x0, y0, x1, y1)
        x, y, th = start_pose
        self.x, self.y, self.th = x, y, th
        self.t = 0.0
        self.motors = {}
        self.sensor = None
        self.reads = 0
        self.gain = {p: 1 + self.rng.uniform(-WHEEL_MISMATCH, WHEEL_MISMATCH)
                     for p in (LEFT_PORT, RIGHT_PORT)}
        self.next_check = 0.0
        self.min_clear = float("inf")
        self.near_events = []        # (t, x, y, clearance) each time it gets within NEAR_WALL
        self.contact_events = []     # same, for actually touching (clearance <= 0)
        self._near = False
        self._contact = False
        self.max_penetration = 0.0
        self.trace = []              # (t, x, y, th) every CHECK_EVERY
        self.aborted = False
        self.following = False       # set by the harness while the script is wall-following
        self.min_clear_follow = float("inf")

    # ---------- motors / physics ----------

    def register_motor(self, m):
        self.motors[m.port] = m

    def stop_all(self):
        for m in self.motors.values():
            m.target_dps = 0.0

    def advance(self, seconds):
        if seconds <= 0:
            seconds = 1e-4          # time.sleep(0) still costs a little
        end = self.t + seconds
        while self.t < end - 1e-12:
            dt = min(DT, end - self.t)
            self._step(dt)
            self.t += dt
            if self.t >= self.next_check:
                self.next_check = self.t + CHECK_EVERY
                self._check_walls()
                self.trace.append((round(self.t, 3), round(self.x, 2), round(self.y, 2),
                                   round(math.degrees(self.th), 1)))
        if self.t > SIM_ABORT and not self.aborted:
            self.aborted = True
            raise SimAbort("script still running after %.0f s of sim time" % SIM_ABORT)

    def _step(self, dt):
        k = 1 - math.exp(-dt / MOTOR_TAU)
        for m in self.motors.values():
            m.dps += (m.target_dps - m.dps) * k
            m.encoder += m.dps * dt
        L = self.motors.get(LEFT_PORT)
        R = self.motors.get(RIGHT_PORT)
        if L is None or R is None:
            return
        vl = MOTOR_DIRECTION * L.dps * math.pi / 180 * WHEEL_RADIUS * self.gain[LEFT_PORT]
        vr = MOTOR_DIRECTION * R.dps * math.pi / 180 * WHEEL_RADIUS * self.gain[RIGHT_PORT]
        v = (vl + vr) / 2
        w = (vr - vl) / TRACK
        mid = self.th + w * dt / 2
        self.x += v * math.cos(mid) * dt
        self.y += v * math.sin(mid) * dt
        self.th += w * dt

    # ---------- walls ----------

    def body_corners(self):
        c, s = math.cos(self.th), math.sin(self.th)
        pts = []
        for ax, ay in ((AXLE_TO_FRONT, HALF_WIDTH), (AXLE_TO_FRONT, -HALF_WIDTH),
                       (-AXLE_TO_REAR, -HALF_WIDTH), (-AXLE_TO_REAR, HALF_WIDTH)):
            pts.append((self.x + ax * c - ay * s, self.y + ax * s + ay * c))
        return pts

    def _dist_point_body(self, px, py):
        """Distance from a world point to the body rectangle (0 if inside, negative = depth)."""
        c, s = math.cos(self.th), math.sin(self.th)
        dx, dy = px - self.x, py - self.y
        bx = dx * c + dy * s
        by = -dx * s + dy * c
        ox = max(-AXLE_TO_REAR - bx, 0, bx - AXLE_TO_FRONT)
        oy = max(-HALF_WIDTH - by, 0, by - HALF_WIDTH)
        if ox == 0 and oy == 0:
            return -min(bx + AXLE_TO_REAR, AXLE_TO_FRONT - bx, by + HALF_WIDTH, HALF_WIDTH - by)
        return math.hypot(ox, oy)

    def clearance(self):
        corners = self.body_corners()
        best = float("inf")
        for (x0, y0, x1, y1) in self.boxes:
            if abs((x0 + x1) / 2 - self.x) > 60 or abs((y0 + y1) / 2 - self.y) > 60:
                continue
            for (px, py) in corners:
                ox = max(x0 - px, 0, px - x1)
                oy = max(y0 - py, 0, py - y1)
                if ox == 0 and oy == 0:
                    d = -min(px - x0, x1 - px, py - y0, y1 - py)
                else:
                    d = math.hypot(ox, oy)
                best = min(best, d)
            for (px, py) in ((x0, y0), (x1, y0), (x1, y1), (x0, y1)):
                best = min(best, self._dist_point_body(px, py))
        return best

    def _check_walls(self):
        d = self.clearance()
        self.min_clear = min(self.min_clear, d)
        if self.following:
            self.min_clear_follow = min(self.min_clear_follow, d)
        if d < NEAR_WALL and not self._near:
            self.near_events.append((round(self.t, 2), round(self.x, 1), round(self.y, 1), round(d, 1)))
        self._near = d < NEAR_WALL
        if d <= 0:
            self.max_penetration = max(self.max_penetration, -d)
            if not self._contact:
                self.contact_events.append((round(self.t, 2), round(self.x, 1), round(self.y, 1)))
        self._contact = d <= 0

    # ---------- ultrasonic ----------

    def true_range(self):
        c, s = math.cos(self.th), math.sin(self.th)
        sx = self.x + self.sensor_pos[0] * c - self.sensor_pos[1] * s
        sy = self.y + self.sensor_pos[0] * s + self.sensor_pos[1] * c
        a = self.th + self.sensor_dir
        if self.turret_port and self.turret_port in self.motors:
            a += math.radians(self.motors[self.turret_port].encoder)   # + = turned left
        dx, dy = math.cos(a), math.sin(a)
        best_t, best_n = None, None
        for box in self.boxes:
            hit = _ray_box(sx, sy, dx, dy, box)
            if hit and (best_t is None or hit[0] < best_t):
                best_t, best_n = hit
        if best_t is None or best_t > US_MAX:
            return US_MAX
        inc = math.acos(min(1.0, abs(dx * best_n[0] + dy * best_n[1])))
        if inc > ECHO_MAX_INCIDENCE:
            return US_MAX                    # echo bounced away
        return best_t

    def read_us(self):
        self.reads += 1
        if self.reads <= WARMUP_NONE_READS:
            return None
        r = self.rng.random()
        if r < JUNK_RATE:
            kind = self.rng.randrange(3)
            if kind == 0:
                return US_MAX
            if kind == 1:
                return round(self.rng.uniform(100, 250), 1)
            return round(self.rng.uniform(2, 6), 1)
        d = self.true_range()
        if d >= US_MAX:
            return US_MAX
        d = max(0.0, d + self.rng.gauss(0, US_NOISE))
        return round(d, 1)


def _light(world, port):
    ahead, left = LIGHT_SENSORS[port]
    c, s = math.cos(world.th), math.sin(world.th)
    px = world.x + ahead * c - left * s
    py = world.y + ahead * s + left * c
    dx = abs(px - round(px / TILE) * TILE)
    dy = abs(py - round(py / TILE) * TILE)
    base = LIGHT_LINE if min(dx, dy) <= LINE_HALF_WIDTH else LIGHT_WOOD
    v = int(round((base + world.rng.gauss(0, LIGHT_NOISE)) / 4))
    return [1, v, v, v, v]              # same shape as the real NXTColorSensor.get_value()


World.light_value = _light


def _ray_box(ox, oy, dx, dy, box):
    """Ray vs axis-aligned box. Returns (distance, entry face normal) or None."""
    x0, y0, x1, y1 = box
    t_enter, t_exit = -math.inf, math.inf
    normal = None
    for o, d, lo, hi, axis in ((ox, dx, x0, x1, 0), (oy, dy, y0, y1, 1)):
        if abs(d) < 1e-12:
            if o < lo or o > hi:
                return None
            continue
        if d > 0:
            te, tx, n = (lo - o) / d, (hi - o) / d, -1
        else:
            te, tx, n = (hi - o) / d, (lo - o) / d, 1
        if te > t_enter:
            t_enter = te
            normal = (n, 0) if axis == 0 else (0, n)
        t_exit = min(t_exit, tx)
    if t_enter > t_exit or t_enter < 0 or normal is None:
        return None          # miss, or the sensor is inside the box
    return t_enter, normal


# ---------- streets ----------

DIRS = {"E": (1, 0), "N": (0, 1), "W": (-1, 0), "S": (0, -1)}


def build_street(start_cell, headings, extra_boxes=()):
    """
    start_cell: (i, j) tile index of the first street tile.
    headings: one letter per street tile, the direction the robot LEAVES that tile.
              The robot enters tile 0 going headings[0].
    Boxes go on every tile touching the street (incl. diagonals), except
    behind the entrance and past the exit, like the sample map.
    Returns dict with boxes, start pose, expected segments, corner centres.
    """
    cells = [start_cell]
    for h in headings[:-1]:
        d = DIRS[h]
        cells.append((cells[-1][0] + d[0], cells[-1][1] + d[1]))
    street = set(cells)
    assert len(street) == len(cells), "street crosses itself"

    boxes_cells = set()
    for idx, (ci, cj) in enumerate(cells):
        for di in (-1, 0, 1):
            for dj in (-1, 0, 1):
                n = (ci + di, cj + dj)
                if n in street:
                    continue
                if idx == 0:
                    h = DIRS[headings[0]]
                    if di * h[0] + dj * h[1] < 0:
                        continue
                if idx == len(cells) - 1:
                    h = DIRS[headings[-1]]
                    if di * h[0] + dj * h[1] > 0:
                        continue
                boxes_cells.add(n)
    # a 1-wide street needs walls: no two street tiles may touch unless consecutive
    boxes = [(i * TILE, j * TILE, (i + 1) * TILE, (j + 1) * TILE) for (i, j) in sorted(boxes_cells)]
    boxes += list(extra_boxes)

    def centre(c):
        return ((c[0] + 0.5) * TILE, (c[1] + 0.5) * TILE)

    h0 = DIRS[headings[0]]
    c0 = centre(cells[0])
    entrance = (c0[0] - h0[0] * TILE / 2, c0[1] - h0[1] * TILE / 2)
    hl = DIRS[headings[-1]]
    cl = centre(cells[-1])
    exit_pt = (cl[0] + hl[0] * TILE / 2, cl[1] + hl[1] * TILE / 2)

    points = [entrance]
    turns = []
    corners = []
    for i in range(1, len(cells)):
        a, b = DIRS[headings[i - 1]], DIRS[headings[i]]
        if a != b:
            cross = a[0] * b[1] - a[1] * b[0]
            turns.append("left" if cross > 0 else "right")
            points.append(centre(cells[i]))
            corners.append({"centre": centre(cells[i]), "turn": turns[-1], "heading_in": a})
    points.append(exit_pt)
    turns.append("end")
    expected = []
    for k in range(len(points) - 1):
        (x0, y0), (x1, y1) = points[k], points[k + 1]
        expected.append({"length_cm": round(abs(x1 - x0) + abs(y1 - y0), 1), "turn": turns[k]})

    start_heading = math.atan2(h0[1], h0[0])
    return {
        "cells": cells, "boxes": boxes, "entrance": entrance, "exit": exit_pt,
        "exit_heading": hl, "start_heading": start_heading,
        "expected": expected, "corners": corners,
    }
