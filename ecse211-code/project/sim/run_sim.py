#!/usr/bin/env python3
"""
Run street_map_command.py against virtual streets.

    python3 sim/run_sim.py                 # all scenarios, 20 seeds each
    python3 sim/run_sim.py --seeds 50 --only 1 3
    python3 sim/run_sim.py --script path/to/other_version.py

Per-run logs go to sim/out/<scenario>/seed_<n>/ (stdout, map, sensor log, trace).
"""

import argparse
import contextlib
import importlib.util
import io
import json
import math
import os
import random
import statistics
import sys
import time
import traceback
from multiprocessing import Pool

SIM_DIR = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, SIM_DIR)          # so "from utils.brick import ..." finds the fake

import world as W                    # noqa: E402
from utils import brick              # noqa: E402

DEFAULT_SCRIPT = os.path.join(os.path.dirname(SIM_DIR), "street_map_command.py")
OUT = os.path.join(SIM_DIR, "out")
MATCH_TOL = W.TILE / 4               # cm, a length is "right" if within a quarter tile
START_LATERAL = 1.0                  # cm, +/- hand placement error at the entrance
START_HEADING = 2.0                  # deg, +/-


def scenario(num, seed):
    rng = random.Random(1000 * num + seed)
    if num == 1:
        name = "1 straight, right turn, end"
        s = W.build_street((0, 2), "EEEESSS")
    elif num == 2:
        name = "2 straight, LEFT turn, end"
        s = W.build_street((0, 1), "EEEENNN")
    elif num == 3:
        name = "3 S-bend: right, 1 tile, left"
        s = W.build_street((0, 3), "EESSEEE")
    elif num == 4:
        name = "4 U-shape: two rights, 1 tile apart"
        s = W.build_street((0, 3), "EEESSWWW")
    elif num == 5:
        name = "5 like #1, box 40-60 cm past exit"
        base = W.build_street((0, 2), "EEEESSS")
        ex, ey = base["exit"]
        hx, hy = base["exit_heading"]
        rx, ry = hy, -hx                          # robot's right when leaving
        dist = rng.uniform(40, 60)                # exit line -> near face of the box
        off = rng.uniform(-0.5, 1.5) * W.TILE     # sideways, mostly toward the sensor side
        cx = ex + hx * (dist + W.TILE / 2) + rx * off
        cy = ey + hy * (dist + W.TILE / 2) + ry * off
        box = (cx - W.TILE / 2, cy - W.TILE / 2, cx + W.TILE / 2, cy + W.TILE / 2)
        s = W.build_street((0, 2), "EEEESSS", extra_boxes=[box])
        s["note"] = "box at %.0f cm past exit, %.0f cm to the right" % (dist, off)
    elif num == 6:
        name = "6 long straight (8 tiles)"
        s = W.build_street((0, 2), "EEEEEEEE")
    elif num == 7:
        name = "6b long winding (16 tiles, 3 turns)"
        s = W.build_street((0, 3), "EEEEEESSWWWWWWSS")
    elif num == 8:
        name = "4b U-shape, equal arms (middle wall ends at exit)"
        s = W.build_street((0, 3), "EEESSWWWW")
    else:
        raise ValueError(num)
    s["name"] = name
    # robot axle on the entrance line, centred and straight, +/- hand placement error
    ex, ey = s["entrance"]
    th = s["start_heading"]
    lat = rng.uniform(-START_LATERAL, START_LATERAL)
    s["start_pose"] = (ex - math.sin(th) * lat, ey + math.cos(th) * lat,
                       th + math.radians(rng.uniform(-START_HEADING, START_HEADING)))
    return s


def run_once(args):
    num, seed, script, cutoff, design = args
    W.ECHO_MAX_INCIDENCE = math.radians(cutoff)
    s = scenario(num, seed)
    run_dir = os.path.join(OUT, design, "scn%d" % num, "seed_%02d" % seed)
    os.makedirs(run_dir, exist_ok=True)
    for f in ("street_map.json", "street_map_log.csv"):
        p = os.path.join(run_dir, f)
        if os.path.exists(p):
            os.remove(p)

    world = W.World(s["boxes"], s["start_pose"], seed, design=design)
    brick.WORLD = world
    turns = []

    real_time, real_sleep = time.time, time.sleep
    time.time = lambda: 1_700_000_000.0 + world.t
    time.sleep = world.advance
    old_cwd = os.getcwd()
    os.chdir(run_dir)
    out = io.StringIO()
    crash = None
    try:
        spec = importlib.util.spec_from_file_location("robot_script_%d_%d" % (num, seed), script)
        mod = importlib.util.module_from_spec(spec)
        with contextlib.redirect_stdout(out):
            spec.loader.exec_module(mod)
            if hasattr(mod, "corner_turn"):            # turret design: log where each corner turn starts
                orig_ct = mod.corner_turn

                def logged_ct(direction, *rest):
                    turns.append({"t": round(world.t, 2), "x": world.x, "y": world.y,
                                  "angle": 90 * direction})
                    return orig_ct(direction, *rest)
                mod.corner_turn = logged_ct
            else:
                orig_turn = mod.turn

                def logged_turn(angle_deg):
                    turns.append({"t": round(world.t, 2), "x": world.x, "y": world.y,
                                  "angle": angle_deg})
                    return orig_turn(angle_deg)
                mod.turn = logged_turn
            follow_name = "drive_segment" if hasattr(mod, "drive_segment") else "follow_until_event"
            orig_follow = getattr(mod, follow_name)

            def logged_follow(*a, **k):
                world.following = True
                try:
                    return orig_follow(*a, **k)
                finally:
                    world.following = False
            setattr(mod, follow_name, logged_follow)
            mod.main()
    except BaseException as e:          # noqa: BLE001 - report anything the script does
        crash = "%s: %s" % (type(e).__name__, e)
        out.write("\n" + traceback.format_exc())
    finally:
        time.time, time.sleep = real_time, real_sleep
        os.chdir(old_cwd)

    with open(os.path.join(run_dir, "stdout.txt"), "w") as f:
        f.write(out.getvalue())
    with open(os.path.join(run_dir, "trace.csv"), "w") as f:
        f.write("t,x,y,heading_deg\n")
        for row in world.trace:
            f.write("%s,%s,%s,%s\n" % row)

    map_path = os.path.join(run_dir, "street_map.json")
    segments = json.load(open(map_path)) if os.path.exists(map_path) else []

    # --- compare with the real street ---
    expected = s["expected"]
    got_turns = [g["turn"] for g in segments]
    exp_turns = [e["turn"] for e in expected]
    length_err = []
    for g, e in zip(segments, expected):
        length_err.append(None if g.get("length_cm") is None else round(g["length_cm"] - e["length_cm"], 1))
    match = (got_turns == exp_turns and len(length_err) == len(expected)
             and all(x is not None and abs(x) <= MATCH_TOL for x in length_err))

    # where it actually turned vs the middle of the corner tile
    big_turns = [t for t in turns if abs(t["angle"]) > 45]
    turn_pos = []
    for k, t in enumerate(big_turns):
        if k < len(s["corners"]):
            c = s["corners"][k]
            dx, dy = t["x"] - c["centre"][0], t["y"] - c["centre"][1]
            hx, hy = c["heading_in"]
            along = dx * hx + dy * hy           # + = past the middle of the corner tile
            side = -dx * hy + dy * hx           # + = left of the middle
            turn_pos.append({"along": round(along, 1), "side": round(side, 1)})

    return {
        "num": num, "seed": seed, "name": s["name"], "note": s.get("note", ""),
        "match": match, "crash": crash,
        "expected": expected, "got": segments, "length_err": length_err,
        "turn_pos": turn_pos, "time": round(world.t, 1), "nav": nav_estimate(s),
        "near_wall": world.near_events, "contacts": world.contact_events,
        "min_clear": round(world.min_clear, 1),
        "min_clear_follow": round(world.min_clear_follow, 1),
        "max_penetration": round(world.max_penetration, 1),
        "run_dir": os.path.relpath(run_dir, os.path.dirname(SIM_DIR)),
    }


def nav_estimate(s):
    """Rough time to drive origin -> entrance and exit -> origin (Manhattan, 2 turns per leg),
    at 150 and at 300 deg/s. Same for both designs; boxes in the way are ignored."""
    out = {}
    for dps in (150, 300):
        v = dps * math.pi / 180 * W.WHEEL_RADIUS
        t = 0.0
        for (x, y) in (s["entrance"], s["exit"]):
            t += (abs(x) + abs(y)) / v + 2 * (90 * W.TRACK / (2 * W.WHEEL_RADIUS) / 90 + 0.6)
        out[dps] = round(t, 1)
    return out


def fmt_map(segs):
    return " | ".join("%.0f %s" % (s["length_cm"], s["turn"]) for s in segs) or "(no map)"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seeds", type=int, default=20)
    ap.add_argument("--only", type=int, nargs="*", default=[1, 2, 3, 4, 5, 6, 7])
    ap.add_argument("--script", default=None)
    ap.add_argument("--design", choices=["45", "turret"], default="45")
    ap.add_argument("--quiet", action="store_true")
    ap.add_argument("--echo-cutoff", type=float, default=50.0,
                    help="deg from straight-on beyond which the echo is lost")
    a = ap.parse_args()

    script = a.script or (DEFAULT_SCRIPT if a.design == "45" else os.path.join(SIM_DIR, "turret_design.py"))
    jobs = [(n, sd, os.path.abspath(script), a.echo_cutoff, a.design) for n in a.only for sd in range(a.seeds)]
    with Pool() as pool:
        results = pool.map(run_once, jobs)
    os.makedirs(OUT, exist_ok=True)
    with open(os.path.join(OUT, "results.json"), "w") as f:
        json.dump(results, f, indent=1)

    for n in a.only:
        rs = [r for r in results if r["num"] == n]
        ok = sum(r["match"] for r in rs)
        times = [r["time"] for r in rs]
        print("\n" + "=" * 78)
        print("%s   expected: %s" % (rs[0]["name"], fmt_map(rs[0]["expected"])))
        print("map correct: %d/%d    time: mean %.0f s, max %.0f s    "
              "runs touching a wall: %d    runs within 5 cm: %d    min clearance: %.1f cm"
              % (ok, len(rs), statistics.mean(times), max(times),
                 sum(1 for r in rs if r["contacts"]), sum(1 for r in rs if r["near_wall"]),
                 min(r["min_clear"] for r in rs)))
        alongs = [p["along"] for r in rs for p in r["turn_pos"]]
        sides = [p["side"] for r in rs for p in r["turn_pos"]]
        if alongs:
            print("turn point vs corner-tile middle: along %+.1f..%+.1f cm (mean %+.1f), "
                  "sideways %+.1f..%+.1f cm" % (min(alongs), max(alongs),
                                                statistics.mean(alongs), min(sides), max(sides)))
        if not a.quiet:
            for r in rs:
                flag = "OK  " if r["match"] else "FAIL"
                extra = ("  CRASH " + r["crash"]) if r["crash"] else ""
                print("  %s seed %2d  %5.0fs  %-55s touch:%d  err:%s %s%s" % (
                    flag, r["seed"], r["time"], fmt_map(r["got"]), len(r["contacts"]),
                    r["length_err"], r["note"], extra))


if __name__ == "__main__":
    main()
