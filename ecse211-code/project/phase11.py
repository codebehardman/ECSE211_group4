#!/usr/bin/env python3
"""
ECSE 211 Phase 1 for the REBUILT robot (fixed right ultrasonic, front touch sensor): MAPPING ONLY.
No driving from or back to the origin yet.

    python3 phase11.py                       map relative to the entrance
    python3 phase11.py s1x s1y s2x s2y       same, map also given in grid coordinates (e.g. 1 3 1 2)
    python3 phase11.py s1x s1y s2x s2y origin
                                             start at the origin instead: axle centred on (0, 0), facing +y;
                                             drive over open floor to the entrance (along y, then x, then 1 tile
                                             into the entrance; 90 deg spins), then map

Place the robot by hand: wheel axle on the entrance line (between s1 and s2), centred, facing into
the street (s1 on its left). It follows the right wall (turret_map11.py), uses the grid lines under it
(two light sensors) to correct its position and heading, turns at every corner,
stops at the end of the street, prints the map and saves phase11_map.json; every reading goes to
phase11_log.csv. Ctrl+C / pkill stops it cleanly (reset_brick in finally).
"""

import heapq
import json
import math
import signal
import sys
import time
from utils.brick import Motor, EV3UltrasonicSensor, TouchSensor, EV3ColorSensor, NXTColorSensor, reset_brick, BrickPi3
import turret_map11 as tm

MAP_X = (-1, 8)               # grid range (spec)
MAP_Y = (-1, 4)

T = tm.TILE
DIRS = [(1, 0), (0, 1), (-1, 0), (0, -1)]       # +x, +y, -x, -y (index + 1 = turn left)
DIR_NAME = ["+x", "+y", "-x", "-y"]


def on_sigterm(signum, frame):
    raise KeyboardInterrupt


def fmt(v):
    v = round(v * 2) / 2
    return ("%d" % v) if v == int(v) else ("%.1f" % v)


def pt(p):
    return "(%s, %s)" % (fmt(p[0] / T), fmt(p[1] / T))


def tile_at(x, y):
    return (math.floor(x / T), math.floor(y / T))


def in_map_tile(t):
    return MAP_X[0] <= t[0] < MAP_X[1] and MAP_Y[0] <= t[1] < MAP_Y[1]


def street_tiles(points):
    """Tiles the street passes through, from the list of path points (entrance, corners, exit), in cm."""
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


def map_problems(points, on_grid):
    """Reasons the map can't be right (one tile wide, never crossing itself, on the 9 x 5 grid), or []."""
    probs = []
    for a, b in zip(points, points[1:]):
        if math.hypot(b[0] - a[0], b[1] - a[1]) < T / 2:
            probs.append("a piece of street shorter than half a tile ending at %s" % pt(b))
    seen = []
    for a, b in zip(points, points[1:]):
        for t in street_tiles([a, b]):
            if t in seen and t != seen[-1]:
                probs.append("street crosses itself at (%d,%d)" % t)
            if t not in seen:
                seen.append(t)
    if on_grid:
        for t in seen:
            if not in_map_tile(t):
                probs.append("street square (%d,%d) is off the map" % t)
    return probs


def entrance_from(s1, s2):
    """Entrance middle (cm) and direction index into the street (s1 on the left)."""
    lx, ly = s1[0] - s2[0], s1[1] - s2[1]               # s2 -> s1 = the robot's left
    if abs(lx) + abs(ly) != 1 or (lx and ly):
        return None, None
    d = (ly, -lx)                                       # left turned 90 deg right = into the street
    h = DIRS.index((int(d[0]), int(d[1])))
    return ((s1[0] + s2[0]) / 2 * T, (s1[1] + s2[1]) / 2 * T), h


def to_grid(p, entrance, h0):
    """Street frame (entrance (0, 0), +x into the street, +y left) -> board cm."""
    fx, fy = DIRS[h0]
    lx, ly = DIRS[(h0 + 1) % 4]
    return (entrance[0] + fx * p[0] + lx * p[1], entrance[1] + fy * p[0] + ly * p[1])


def draw(tiles, entrance_tile, exit_tile):
    """Text picture of the street squares (# street, S first square, E last square), +y up."""
    xs = [t[0] for t in tiles]
    ys = [t[1] for t in tiles]
    rows = []
    for y in range(max(ys), min(ys) - 1, -1):
        row = "%3d " % y
        for x in range(min(xs), max(xs) + 1):
            t = (x, y)
            row += " S" if t == entrance_tile else " E" if t == exit_tile else " #" if t in tiles else " ."
        rows.append(row)
    rows.append("    " + "".join("%2d" % x for x in range(min(xs), max(xs) + 1)))
    return "\n".join(rows)


# ---------- back to the origin (after the street is finished) ----------

H = T / 2                     # planning step: half a tile
CLEAR = 2.0                   # cm kept from boxes and the board edge when planning
F_, B_, W_ = tm.BODY_FRONT, tm.BODY_BACK, tm.BODY_HALF          # 27 x 22 rectangle: 25 front, 2 back, 11 each side
SPIN_R = math.hypot(F_, W_) + CLEAR                             # circle the front corners sweep in a spin
TRAVEL_CMS = tm.DRIVE_SPEED * tm.CM_PER_DEG
MAP_WALL_SPEED = 200          # deg/s, wall following while mapping (150 before; 128 s run on layout 4)
SPIN_COST, CORNER_COST, BACK_FACTOR = 5.0, 12.0, 1.5            # planner costs (s; corner on open floor ~12 s)
HOME_TIME_LIMIT = 300         # s for the whole run from the origin (approach + mapping + way back)
MAX_REPLANS = 3               # touches on the way back before giving up


def tile_rect(t):
    return (t[0] * T, t[1] * T, (t[0] + 1) * T, (t[1] + 1) * T)


def footprint(x, y, h):
    dx, dy = DIRS[h]
    f, b, w = F_ + CLEAR, B_ + CLEAR, W_ + CLEAR
    if dx:
        xs = sorted((x - dx * b, x + dx * f))
        return (xs[0], y - w, xs[1], y + w)
    ys = sorted((y - dy * b, y + dy * f))
    return (x - w, ys[0], x + w, ys[1])


def overlap(a, b):
    return a[0] < b[2] - 0.01 and b[0] < a[2] - 0.01 and a[1] < b[3] - 0.01 and b[1] < a[3] - 0.01


PLAN_X_MIN = -0.5 * T         # cm: planned moves keep the body right of this (the board left of the origin is
                              # narrower than a full tile: a plan that drove up to (0, 0) facing -x nearly fell off)


def inside_map(r):
    return (r[0] >= PLAN_X_MIN - 0.01 and r[2] <= MAP_X[1] * T + 0.01 and
            r[1] >= MAP_Y[0] * T - 0.01 and r[3] <= MAP_Y[1] * T + 0.01)


def foot_ok(x, y, h, boxes):
    r = footprint(x, y, h)
    return inside_map(r) and not any(overlap(r, tile_rect(b)) for b in boxes)


def spin_ok(x, y, boxes):
    if min(x - PLAN_X_MIN, MAP_X[1] * T - x, y - MAP_Y[0] * T, MAP_Y[1] * T - y) < SPIN_R:
        return False
    for b in boxes:
        x0, y0, x1, y1 = tile_rect(b)
        if math.hypot(max(x0 - x, 0.0, x - x1), max(y0 - y, 0.0, y - y1)) < SPIN_R:
            return False
    return True


# ---------- corner turns on open floor: checked against boxes and the board edge ----------

EDGE_CLEAR = 1.0              # cm every corner of the body keeps from boxes / the board edge in a checked turn
EDGE_FALLBACK = (0.0, -2.0, -4.0)   # cm: if no stepped turn keeps EDGE_CLEAR, the tightest still accepted, in order
                              # (still far better than the quick turn, ~10 cm over the edge at a 1-tile corner)
STEP_TURN = (10.0, 5.0)       # deg per spin step of a stepped turn: tried in this order
STEP_MOVE_MAX = 25.0          # cm, longest move between two spin steps (tried in 1 cm steps)


def body_points(x, y, a):
    """Corners and side midpoints of the 27 x 22 body (axle at x, y; a = heading in radians)."""
    c, s_ = math.cos(a), math.sin(a)
    mid = (F_ - B_) / 2
    return [(x + bx * c - by * s_, y + bx * s_ + by * c)
            for bx, by in ((-B_, -W_), (-B_, W_), (F_, -W_), (F_, W_), (mid, -W_), (mid, W_), (F_, 0.0), (-B_, 0.0))]


def clearance(x, y, a, boxes):
    """Smallest gap (cm, negative = overlap) from the body to the board edge (left: PLAN_X_MIN) and the boxes."""
    best = 99.0
    rects = [tile_rect(b) for b in boxes]
    for px, py in body_points(x, y, a):
        best = min(best, px - PLAN_X_MIN, MAP_X[1] * T - px, py - MAP_Y[0] * T, MAP_Y[1] * T - py)
        for x0, y0, x1, y1 in rects:
            dx, dy = max(x0 - px, 0.0, px - x1), max(y0 - py, 0.0, py - y1)
            if dx == 0 and dy == 0:
                best = min(best, -min(px - x0, x1 - px, py - y0, y1 - py))
            else:
                best = min(best, math.hypot(dx, dy))
    c, s_ = math.cos(a), math.sin(a)
    for x0, y0, x1, y1 in rects:                      # box corners poking into the body
        for cx, cy in ((x0, y0), (x0, y1), (x1, y0), (x1, y1)):
            u, v = (cx - x) * c + (cy - y) * s_, -(cx - x) * s_ + (cy - y) * c
            if -B_ < u < F_ and -W_ < v < W_:
                best = min(best, -min(u + B_, F_ - u, W_ - abs(v)))
    return best


def near_boxes(x, y, boxes, r=80.0):
    """Boxes within r cm of x, y (the only ones a turn there can reach)."""
    out = []
    for b in boxes:
        x0, y0, x1, y1 = tile_rect(b)
        if math.hypot(max(x0 - x, 0.0, x - x1), max(y0 - y, 0.0, y - y1)) < r:
            out.append(b)
    return out


def sweep_spin(x, y, a, da, boxes):
    return min(clearance(x, y, a + da * k / 4, boxes) for k in range(5))


def sweep_move(x, y, a, d, boxes):
    n = max(1, int(abs(d) / 3))
    return min(clearance(x + d * k / n * math.cos(a), y + d * k / n * math.sin(a), a, boxes) for k in range(n + 1))


def corner_clearance(x, y, a, t, boxes):
    """Gap left by the street-style corner turn (stop before the middle, spin, forward, spin) from x, y, a."""
    c = tm.CORNER[t]
    boxes = near_boxes(x, y, boxes)
    sh, k = math.radians(c["shift"]), tm.TURN_SCALE[t]
    a1 = a + t * (math.pi / 2 - sh) * k
    d = tm.shift_dist(t)
    x2, y2 = x + d * math.cos(a1), y + d * math.sin(a1)
    return min(sweep_spin(x, y, a, a1 - a, boxes), sweep_move(x, y, a1, d, boxes),
               sweep_spin(x2, y2, a1, t * sh * k, boxes))


BEAM = 40                     # positions kept after each spin step in the stepped-turn search
STEP_MOVES = [float(m) for m in range(-24, 25, 2)]   # cm tried along the heading before each spin step


def stepped_turn_plan(x, y, a, t, boxes, step):
    """Spin t * 90 deg in steps of `step` deg, moving along the heading (up to 24 cm either way) before each
    step: a search over those moves that keeps every corner EDGE_CLEAR from boxes and the board edge, the
    most room first, then the least driving. Returns ([("move", cm) / ("spin", deg)], x, y, worst gap) or
    None."""
    da = math.radians(step) * t
    boxes = near_boxes(x, y, boxes)
    beam = [(99.0, 0.0, x, y, [])]                    # (worst gap, cm driven, x, y, actions)
    for k in range(int(round(90 / step))):
        ang = a + da * k
        found = {}
        for worst, drove, px, py, acts in beam:
            for m in STEP_MOVES:
                nx, ny = px + m * math.cos(ang), py + m * math.sin(ang)
                cell = (round(nx / 2), round(ny / 2))
                g = sweep_move(px, py, ang, m, boxes) if m else 99.0
                if g < EDGE_CLEAR:
                    continue
                g = min(g, sweep_spin(nx, ny, ang, da, boxes))
                if g < EDGE_CLEAR:
                    continue
                w = min(worst, g)
                key = (min(w, 4.0), -(drove + abs(m)))  # 4+ cm of room counts the same: then the least driving
                if cell not in found or key > found[cell][0]:
                    na = acts + ([("move", m)] if m else []) + [("spin", step * t)]
                    found[cell] = (key, (w, drove + abs(m), nx, ny, na))
        if not found:
            return None
        beam = [v for _, v in sorted(found.values(), key=lambda e: e[0], reverse=True)[:BEAM]]
    w, _, x, y, acts = beam[0]
    return acts, x, y, w


def tile_free(t, boxes):
    return in_map_tile(t) and t not in boxes


def wall_boxes(street, entrance, h_in, exit_, h_out):
    """Wall boxes: every tile around the street (8 neighbours), except the rows just outside the entrance
    and the exit."""
    open_ = set()
    for p, h, sg in ((entrance, h_in, -1), (exit_, h_out, 1)):
        dx, dy = DIRS[h]
        c = (p[0] + sg * dx * H, p[1] + sg * dy * H)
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


def plan(start, goals, boxes):
    """Cheapest path on a half-tile lattice from start (X, Y, h) (half tiles) to any of goals {(X, Y)}.
    Moves: half a tile forward / back; spin 90 where the whole spin circle is clear; corner turn (as in the
    street) around the middle of a free tile. Returns [("move", cm) / ("spin", +-1) / ("corner", +-1)] or None."""
    def ok(X, Y, h):
        return foot_ok(X * H, Y * H, h, boxes)
    if not ok(*start):
        return None
    dist, prev, q = {start: 0.0}, {}, [(0.0, start)]
    while q:
        c, st = heapq.heappop(q)
        if c > dist.get(st, 1e9):
            continue
        X, Y, h = st
        if (X, Y) in goals or (X, Y, h) in goals:
            acts = []
            while st in prev:
                st, a = prev[st]
                acts.append(a)
            out = []
            for a in acts[::-1]:
                if a[0] == "move" and out and out[-1][0] == "move":
                    out[-1] = ("move", out[-1][1] + a[1])
                else:
                    out.append(a)
            return [a for a in out if not (a[0] == "move" and abs(a[1]) < 0.01)]
        dx, dy = DIRS[h]
        nxt = []
        for sg in (1, -1):
            n = (X + sg * dx, Y + sg * dy, h)
            if ok(*n):
                nxt.append((n, H / TRAVEL_CMS * (1 if sg > 0 else BACK_FACTOR), ("move", sg * H)))
        if spin_ok(X * H, Y * H, boxes):
            for t in (1, -1):
                nxt.append(((X, Y, (h + t) % 4), SPIN_COST, ("spin", t)))
        cX, cY = X + dx, Y + dy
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
            if c + cost < dist.get(n, 1e9):
                dist[n] = c + cost
                prev[n] = (st, a)
                heapq.heappush(q, (c + cost, n))
    return None


def stepped_corner(pose, t, boxes):
    """Corner action done as a stepped turn (checked against the boxes and the board edge): turn t * 90 deg
    near the corner, then drive along the new heading to the same end point as the quick corner turn.
    Updates pose. Raises Unexpected if no safe stepped turn is found."""
    dx, dy = DIRS[pose[2]]
    h2 = (pose[2] + t) % 4
    ex, ey = DIRS[h2]
    gx, gy = pose[0] + dx * H + ex * H, pose[1] + dy * H + ey * H    # where the corner action ends
    ang = math.atan2(dy, dx)
    global EDGE_CLEAR
    res, keep = None, EDGE_CLEAR
    try:
        for EDGE_CLEAR in (keep,) + EDGE_FALLBACK:
            for step in STEP_TURN:
                res = stepped_turn_plan(pose[0], pose[1], ang, t, boxes, step)
                if res is not None:
                    break
            if res is not None:
                break
    finally:
        EDGE_CLEAR = keep
    if res is None:
        raise tm.Unexpected("no safe way to turn %s at %s (edge / boxes too close)" % (
            "left" if t > 0 else "right", pt(pose)))
    acts, x, y, worst = res
    print(f"  stepped turn {'left' if t > 0 else 'right'} at {pt(pose)} ({step:.0f} deg steps, "
          f"{worst:.1f} cm kept)", flush=True)
    tm.log("stepped-turn", 0, "", "%d moves, %.0f deg steps, worst gap %.1f" % (len(acts), step, worst))
    for kind, v in acts:
        if kind == "spin":
            if tm.spin(v):
                raise tm.Unexpected("touch during a stepped turn")
        elif v > 0:
            if tm.wheels(v, v, tm.SLOW_SPEED):
                raise tm.Unexpected("touch during a stepped turn")
        else:
            tm.wheels(v, v, tm.BACK_SPEED)
    along = (gx - x) * ex + (gy - y) * ey             # rest of the way along the new heading
    side = -(gx - x) * ey + (gy - y) * ex
    tm.log("stepped-turn", along, "", "%.1f cm along to the end point, %.1f cm off its line" % (along, side))
    if along > 0.3:
        tm.drive_straight(along, False)
    elif along < -0.3:
        tm.wheels(along, along, tm.BACK_SPEED)
    pose[0], pose[1], pose[2] = gx, gy, h2


def describe(acts):
    s = []
    for a in acts:
        if a[0] == "move":
            s.append("%s %.1f cm" % ("forward" if a[1] > 0 else "back", abs(a[1])))
        else:
            s.append("%s %s" % ("spin" if a[0] == "spin" else "corner turn", "left" if a[1] > 0 else "right"))
    return ", ".join(s)


def plan_home(node, boxes):
    """Origin facing +y (as at the start) if it can be reached, else the origin facing any way, else the
    nearest half-tile point next to it."""
    acts = plan(node, {(0, 0, 1)}, boxes)
    if acts is None:
        acts = plan(node, {(0, 0)}, boxes)
    if acts is None:
        acts = plan(node, {(1, 0), (-1, 0), (0, 1), (0, -1)}, boxes)
    return acts


def drive_home(pose, boxes, goal=None, name="the origin"):
    """pose = [x_cm, y_cm, h]. Plan and drive to goal (a set of (X, Y[, h]) half-tile nodes; default: the
    origin, see plan_home); on a touch: stopped, back up to the last half-tile point, mark the square ahead
    as blocked, plan again. Returns True when there."""
    for attempt in range(MAX_REPLANS + 1):
        node = (int(round(pose[0] / H)), int(round(pose[1] / H)), pose[2])
        acts = plan_home(node, boxes) if goal is None else plan(node, goal, boxes)
        if acts is None:
            print(f"No way to {name} found from {pt(pose)} facing {DIR_NAME[pose[2]]}. Stopped.", flush=True)
            return False
        print(f"Way to {name} from {pt(pose)} facing {DIR_NAME[pose[2]]}: {describe(acts)}", flush=True)
        tm.log("home-plan", 0, "", describe(acts))
        try:
            for a in acts:
                dx, dy = DIRS[pose[2]]
                if a[0] == "move":
                    d = a[1]
                    if d > 0:
                        st = (pose[1] if dy else pose[0]) / T
                        tm.drive_straight(d, abs(st - round(st)) > 0.25, tm.OPEN_SPEED)
                    else:
                        tm.wheels(d, d, tm.BACK_SPEED)
                    pose[0] += dx * d
                    pose[1] += dy * d
                elif a[0] == "spin":
                    if tm.spin(90 * a[1]):
                        raise tm.Unexpected("touch during a spin")
                    pose[2] = (pose[2] + a[1]) % 4
                else:
                    t = a[1]
                    ang = math.atan2(dy, dx)
                    sx, sy = pose[0] + dx * (H - tm.CORNER[t]["stop"]), pose[1] + dy * (H - tm.CORNER[t]["stop"])
                    if corner_clearance(sx, sy, ang, t, boxes) < EDGE_CLEAR:
                        stepped_corner(pose, t, boxes)          # the quick turn would swing over an edge / box
                        tm.log("home", 0, "", "%s -> %s facing %s" % (describe([a]), pt(pose), DIR_NAME[pose[2]]))
                        continue
                    tm.drive_straight(H - tm.CORNER[t]["stop"], False) if H > tm.CORNER[t]["stop"] else None
                    lost = tm.corner_turn(t, stepped=False, fast=True)
                    pose[0] += dx * H
                    pose[1] += dy * H
                    pose[2] = (pose[2] + t) % 4
                    ex, ey = DIRS[pose[2]]
                    rest = H - (tm.corner_end(t)[0] - lost)
                    if rest > 0.3:
                        tm.drive_straight(rest, False)
                    elif rest < -0.3:
                        tm.wheels(rest, rest, tm.BACK_SPEED)
                    pose[0] += ex * H
                    pose[1] += ey * H
                tm.log("home", 0, "", "%s -> %s facing %s" % (describe([a]), pt(pose), DIR_NAME[pose[2]]))
            return True
        except tm.Unexpected as e:
            tm.stop(0.1)
            dx, dy = DIRS[pose[2]]
            went = tm.last_drive[0] if a[0] == "move" else 0.0
            back = went - math.floor(went / H + 1e-6) * H          # back to the last half-tile point passed
            print(f"  touch on the way to {name} ({e}): stopped, backing up {back:.1f} cm and looking for another way",
                  flush=True)
            tm.log("home-touch", 0, "", str(e))
            tm.wheels(-max(back, 2.0), -max(back, 2.0), tm.BACK_SPEED)
            pose[0] += dx * (went - max(back, 2.0))
            pose[1] += dy * (went - max(back, 2.0))
            nose = (pose[0] + dx * (F_ + 3), pose[1] + dy * (F_ + 3))
            blocked = tile_at(*nose)
            if blocked in boxes or not in_map_tile(blocked):
                print("  the blocked square was already a wall: can't find another way. Stopped.", flush=True)
                return False
            boxes = set(boxes) | {blocked}
            print(f"  square ({blocked[0]},{blocked[1]}) marked as blocked", flush=True)
    print(f"Too many touches on the way to {name}. Stopped.", flush=True)
    return False


def approach_plan(entrance, h0):
    """Moves from the origin (facing +y) to the entrance: [(spin_deg, heading, dist_cm, start_coord_tiles)].
    Along y to the line one tile before the entrance, along x, then face into the street and drive 1 tile."""
    ax, ay = entrance[0] - DIRS[h0][0] * T, entrance[1] - DIRS[h0][1] * T
    legs = []                                          # (heading index, cm)
    if abs(ay) > 0.5:
        legs.append((1 if ay > 0 else 3, abs(ay)))
    if abs(ax) > 0.5:
        legs.append((0 if ax > 0 else 2, abs(ax)))
    legs.append((h0, T))
    merged = []
    for h, d in legs:
        if merged and merged[-1][0] == h:
            merged[-1] = (h, merged[-1][1] + d)
        else:
            merged.append((h, d))
    moves, h, x, y = [], 1, 0.0, 0.0
    for nh, d in merged:
        turn = {0: 0, 1: 90, 2: 180, 3: -90}[(nh - h) % 4]
        start = (y if nh in (1, 3) else x) / T
        moves.append((turn, nh, d, start))
        x, y, h = x + DIRS[nh][0] * d, y + DIRS[nh][1] * d, nh
    return moves


def main():
    a = sys.argv[1:]
    from_origin = "origin" in a
    a = [x for x in a if x != "origin"]
    if from_origin and len(a) != 4:
        print("origin needs s1 and s2: python3 phase11.py s1x s1y s2x s2y origin   (no motors started)")
        return 2
    s1 = s2 = entrance = h0 = None
    if a:
        try:
            v = [float(x) for x in a]
        except ValueError:
            v = []
        if len(v) != 4:
            print("usage: python3 phase11.py [s1x s1y s2x s2y]   (grid coordinates; no motors started)")
            return 2
        s1, s2 = (v[0], v[1]), (v[2], v[3])
        entrance, h0 = entrance_from(s1, s2)
        if entrance is None:
            print("s1 and s2 must be neighbouring grid points (one tile apart). No motors started.")
            return 2
        print(f"s1 {s1}, s2 {s2} -> entrance {pt(entrance)}, street goes {DIR_NAME[h0]}", flush=True)
    moves = approach_plan(entrance, h0) if from_origin else []
    for turn, nh, d, st in moves:
        print(f"  from the origin: {'spin %+d deg, ' % turn if turn else ''}drive {d / T:g} tiles {DIR_NAME[nh]}",
              flush=True)

    signal.signal(signal.SIGTERM, on_sigterm)
    tm.left_motor = Motor(tm.LEFT_MOTOR_PORT)
    tm.right_motor = Motor(tm.RIGHT_MOTOR_PORT)
    tm.us = EV3UltrasonicSensor(tm.US_SENSOR_PORT)
    tm.touch = TouchSensor(tm.TOUCH_SENSOR_PORT)
    tm.light_left = EV3ColorSensor(tm.LIGHT_LEFT_PORT, mode="red")
    tm.light_right = NXTColorSensor(tm.LIGHT_RIGHT_PORT)
    tm.light_right.brick.set_sensor_type(tm.light_right.port, BrickPi3.SENSOR_TYPE.NXT_COLOR_RED)
    tm.log_file = open("phase11_log.csv", "w")
    tm.log_file.write("time,phase,pos_cm,reading_cm,note\n")
    tm.log_file.flush()
    result = {"s1": s1, "s2": s2, "status": None, "segments": [], "points_street_frame_tiles": []}
    try:
        tw = time.time()
        while (tm.us.get_cm() is None or tm.touch.get_value() is None
               or None in tm.light_values()) and time.time() - tw < 6:
            time.sleep(0.1)
        lv, rv = tm.light_values()
        print(f"Light sensors: left {lv} (line below {tm.LEFT_THRESHOLD}), right {rv} (line below {tm.RIGHT_THRESHOLD})",
              flush=True)
        if lv is None or rv is None:
            print("A light sensor isn't answering: mapping without grid lines.", flush=True)
            if lv is None:
                tm.light_left = None
            if rv is None:
                tm.light_right = None
        if tm.touched():
            print("Touch sensor is pressed before starting (nose against something?). No motors started.",
                  flush=True)
            return 0
        tm.t_start = time.time()
        tm.WALL_SPEED = MAP_WALL_SPEED
        tm.log("ready", 0, "", "sensors ready after %.1f s" % (time.time() - tw))
        if moves:
            try:
                for turn, nh, d, st in moves:
                    if turn:
                        tm.spin(turn)
                    half = abs(st - round(st)) > 0.25
                    tm.log("leg", 0, "", "spin %+d, %.1f cm %s" % (turn, d, DIR_NAME[nh]))
                    tm.drive_straight(d, half, tm.OPEN_SPEED)
            except (tm.Unexpected, tm.Stuck, tm.Timeout) as e:
                tm.stop(0.1)
                print(f"STOPPED on the way to the entrance: {e}", flush=True)
                return 0
            print(f"At the entrance ({time.time() - tm.t_start:.1f} s): mapping", flush=True)

        if moves:
            tm.TIME_LIMIT = HOME_TIME_LIMIT
        segments, points, status = tm.map_street()
        t_map = time.time() - tm.t_start
        tm.stop(0.1)
        result.update(status=status, segments=segments, time_s=round(t_map, 1),
                      points_street_frame_tiles=[[round(p[0] / T, 2), round(p[1] / T, 2)] for p in points])

        print("\n===== STREET MAP =====", flush=True)
        if status != "end":
            print(f"NOT FINISHED ({status}): the map below is only the part mapped so far.", flush=True)
        print("Relative to the entrance (tiles; forward, + = left):", flush=True)
        for i, (s, p) in enumerate(zip(segments, points[1:]), 1):
            what = "END of street" if s["turn"] == "end" else ("corner, turn " + s["turn"])
            print(f"  {i}. {s['tiles']} tiles -> {what} at {pt(p)} (measured {s['measured_cm']} cm)", flush=True)
        if entrance is not None:
            gpts = [to_grid(p, entrance, h0) for p in points]
            tiles = street_tiles(gpts) if len(gpts) > 1 else []
            result["entrance"] = [entrance[0] / T, entrance[1] / T]
            result["points_grid"] = [[p[0] / T, p[1] / T] for p in gpts]
            result["street_tiles"] = tiles
            print(f"Grid coordinates: entrance {pt(entrance)} going {DIR_NAME[h0]} -> "
                  + " -> ".join(pt(p) for p in gpts[1:]), flush=True)
        else:
            gpts = points
            tiles = street_tiles(points) if len(points) > 1 else []
            result["street_tiles_street_frame"] = tiles
        if tiles:
            print("Street squares (lower-left corners): " + " ".join("(%d,%d)" % t for t in tiles), flush=True)
            print(draw(tiles, tiles[0], tiles[-1] if status == "end" else None), flush=True)
            probs = map_problems(gpts, entrance is not None)
            result["problems"] = probs
            if probs:
                print("WARNING, map can't be right: " + "; ".join(probs), flush=True)
        print(f"Mapping took {t_map:.1f} s", flush=True)
        with open("phase11_map.json", "w") as f:
            json.dump(result, f, indent=2)
        print("Saved phase11_map.json", flush=True)

        if moves and status == "end" and len(points) >= 2:
            # the street is finished (no wall ahead and nothing on the right): back onto the exit line, go home
            a_, b_ = points[-2], points[-1]
            L = math.hypot(b_[0] - a_[0], b_[1] - a_[1])
            k = DIRS.index((int(round((b_[0] - a_[0]) / L)), int(round((b_[1] - a_[1]) / L))))
            back = tm.ahead_end[0] - L                  # axle past the exit line
            print(f"\nStreet finished. Backing {back:.1f} cm onto the exit line, then back to the origin", flush=True)
            if back > 0.3:
                tm.wheels(-back, -back, tm.BACK_SPEED)
            h_out = (h0 + k) % 4
            exit_ = gpts[-1]
            boxes = wall_boxes(set(tiles), entrance, h0, exit_, h_out)
            tm.log("home", 0, "", "boxes " + " ".join("(%d,%d)" % b for b in sorted(boxes)))
            try:
                home = drive_home([exit_[0], exit_[1], h_out], boxes)
            except (tm.Unexpected, tm.Stuck, tm.Timeout) as e:
                tm.stop(0.1)
                home = False
                print(f"STOPPED on the way back: {e}", flush=True)
            print(("Back at the origin" if home else "Not back at the origin") +
                  f" ({time.time() - tm.t_start:.1f} s in total)", flush=True)
        elif moves:
            print("The street isn't finished, so not going back to the origin.", flush=True)
    except KeyboardInterrupt:
        print("Stopped.", flush=True)
    finally:
        try:
            tm.set_speeds(0, 0)
        finally:
            reset_brick()
            tm.log_file.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
