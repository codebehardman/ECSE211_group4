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
        tm.log("ready", 0, "", "sensors ready after %.1f s" % (time.time() - tw))
        if moves:
            try:
                for turn, nh, d, st in moves:
                    if turn:
                        tm.spin(turn)
                    half = abs(st - round(st)) > 0.25
                    tm.log("leg", 0, "", "spin %+d, %.1f cm %s" % (turn, d, DIR_NAME[nh]))
                    tm.drive_straight(d, half)
            except (tm.Unexpected, tm.Stuck, tm.Timeout) as e:
                tm.stop(0.1)
                print(f"STOPPED on the way to the entrance: {e}", flush=True)
                return 0
            print(f"At the entrance ({time.time() - tm.t_start:.1f} s): mapping", flush=True)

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
