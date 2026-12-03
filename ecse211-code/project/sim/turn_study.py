#!/usr/bin/env python3
"""
Corner-turn study: which turn manoeuvre gets the robot around a corner without
touching the walls, and where should it start?

Geometry: corner tile = [0, T] x [0, T], robot arrives heading +x (east) along the
street y in [0, T]. Right corner: branch goes -y. Left corner: branch goes +y.
Positions below are of the WHEEL AXLE CENTRE relative to the middle of the corner
tile: p = along the incoming street (+ = further in), l = sideways (+ = toward the
OUTSIDE of the corner, i.e. away from the branch side).

Each manoeuvre is checked with the exact body outline against the boxes, including
the straight approach before it and 20 cm of driving into the branch after it.
"Robust" clearance = worst case over start errors: p -2..+3 cm, l +/-3 cm, heading +/-2 deg.

    python3 sim/turn_study.py
"""

import itertools
import math
import os
import random
import sys
from multiprocessing import Pool

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import world as W                      # noqa: E402
from utils import brick                # noqa: E402

T = W.TILE
C = T / 2
HT = W.TRACK / 2                       # wheel to centre
CM_PER_DEG = math.pi / 180 * W.WHEEL_RADIUS

DRIVE_DPS = 150                        # BASE_SPEED
SLOW_DPS = 80                          # SLOW_SPEED (reversing / short moves)
SPIN_DPS = 90                          # TURN_SPEED
STOP_TIME = 0.3                        # stop() pause between steps

ERR_P = (-2.0, 0.0, 3.0)
ERR_L = (-3.0, 0.0, 3.0)
ERR_H = (-2.0, 0.0, 2.0)

_BOXES = {}


def boxes(kind):
    if kind not in _BOXES:
        _BOXES[kind] = W.build_street((-3, 0), "EEESSS" if kind == "right" else "EEENNN")["boxes"]
    return _BOXES[kind]


# ---------- manoeuvres ----------
# Steps are written for a RIGHT corner ("inner" side = right):
#   ("S", d)          straight d cm (negative = reverse)
#   ("A", r, angle)   rotate `angle` deg toward the inner side about a point r cm
#                     toward the inner side of the axle centre (r=0: spin in place,
#                     r=HT: pivot on the inner wheel). Negative angle = rotate back.

def to_world(kind, steps):
    """Convert inner-side steps to signed (R left-positive, dtheta CCW-positive)."""
    s = -1 if kind == "right" else 1
    out = []
    for st in steps:
        if st[0] == "S":
            out.append(st)
        else:
            out.append(("A", s * st[1], s * st[2]))
    return out


def start_pose(kind, p, l, h_deg=0.0):
    side = 1 if kind == "right" else -1          # outside of a right corner = +y
    return (C + p, C + side * l, math.radians(h_deg))


def sweep(kind, pose, steps, approach=30.0, after=20.0):
    """Min clearance over approach + manoeuvre + driving on. Returns (clear, end pose)."""
    w = W.World(boxes(kind), pose, 0)
    x, y, th = pose
    x -= approach * math.cos(th)
    y -= approach * math.sin(th)
    best = float("inf")

    def check():
        nonlocal best
        w.x, w.y, w.th = x, y, th
        best = min(best, w.clearance())

    check()
    for st in [("S", approach)] + to_world(kind, steps) + [("S", after)]:
        if st[0] == "S":
            n = max(1, int(abs(st[1]) / 0.5))
            for _ in range(n):
                x += st[1] / n * math.cos(th)
                y += st[1] / n * math.sin(th)
                check()
        else:
            _, R, ang = st
            n = max(1, int(abs(ang)))
            cx, cy = x - R * math.sin(th), y + R * math.cos(th)
            da = math.radians(ang) / n
            for _ in range(n):
                dx, dy = x - cx, y - cy
                x = cx + dx * math.cos(da) - dy * math.sin(da)
                y = cy + dx * math.sin(da) + dy * math.cos(da)
                th += da
                check()
            if st is not None:
                pass
    # undo the "after" drive for the end pose
    x -= after * math.cos(th)
    y -= after * math.sin(th)
    return best, (x, y, th)


def man_time(steps):
    t = 0.0
    for st in steps:
        if st[0] == "S":
            dps = DRIVE_DPS if st[1] > 0 else SLOW_DPS
            t += abs(st[1]) / (dps * CM_PER_DEG)
        else:
            r, ang = abs(st[1]), math.radians(abs(st[2]))
            outer = (r + HT) * ang                # cm the faster wheel travels
            dps = SPIN_DPS if r < HT else DRIVE_DPS
            t += outer / (dps * CM_PER_DEG)
        t += STOP_TIME
    return t


def robust(kind, p, l, steps):
    worst = float("inf")
    for dp, dl, dh in itertools.product(ERR_P, ERR_L, ERR_H):
        c, _ = sweep(kind, start_pose(kind, p + dp, l + dl, dh), steps)
        worst = min(worst, c)
    return worst


# ---------- candidate families ----------

def families():
    fam = {}
    fam["spin in place (current)"] = [[("A", 0, 90)]]
    fam["pivot on inner wheel"] = [[("A", HT, 90)]]
    fam["arc (both wheels forward)"] = [[("A", r, 90)] for r in (8, 10, 12, 14, 16, 18, 20, 24, 28)]
    three = []
    for r1, a1, d, r2 in itertools.product((0, HT, 10), (30, 45, 60), (5, 10, 15, 20), (0, HT, 10)):
        three.append([("A", r1, a1), ("S", -d), ("A", r2, 90 - a1)])
    fam["3-point (turn, back up, turn)"] = three
    return fam


def evaluate(args):
    kind, fam_name, steps, ls = args
    best = None
    for l in ls:
        for p10 in range(-400, -50, 5):             # p from -40 to -5.5 cm, 0.5 cm steps
            p = p10 / 10
            c, end = sweep(kind, start_pose(kind, p, l), steps)
            if best is None or c > best[0]:
                best = (c, p, l, end)
    c, p, l, end = best
    rob = robust(kind, p, l, steps)
    # how well it ends up in the branch: sideways offset from the branch centre, heading error
    x, y, th = end
    off = x - C
    head_err = math.degrees(th) - (-90 if kind == "right" else 90)
    return {"kind": kind, "family": fam_name, "steps": steps, "clear": round(c, 1),
            "robust": round(rob, 1), "p": p, "l": l, "time": round(man_time(steps), 1),
            "end_offset": round(off, 1), "end_head": round(head_err, 1),
            "end_along": round((y - C) * (-1 if kind == "right" else 1), 1)}


def fmt_steps(steps):
    out = []
    for st in steps:
        if st[0] == "S":
            out.append("back %g" % -st[1] if st[1] < 0 else "fwd %g" % st[1])
        else:
            r = st[1]
            what = "spin" if r == 0 else ("pivot" if abs(r - HT) < 1e-6 else "arc r=%g" % r)
            out.append("%s %g°" % (what, st[2]))
    return ", ".join(out)


# ---------- dynamic check with motor lag + wheel mismatch ----------

def run_dynamic(kind, p, l, steps, seed):
    rng = random.Random(seed)
    pose = start_pose(kind, p + rng.uniform(-2, 3), l + rng.uniform(-3, 3), rng.uniform(-2, 2))
    w = W.World(boxes(kind), pose, seed)
    brick.WORLD = w
    L, R = brick.Motor(W.LEFT_PORT), brick.Motor(W.RIGHT_PORT)
    md = W.MOTOR_DIRECTION
    t0 = w.t
    w.next_check = 0

    def run_wheels(vl_cm, vr_cm, dps_fast):
        """Drive the wheels so they travel vl_cm and vr_cm (signed), faster wheel at dps_fast."""
        big = max(abs(vl_cm), abs(vr_cm))
        if big < 1e-6:
            return
        sl, sr = vl_cm / big * dps_fast, vr_cm / big * dps_fast
        tl, tr = abs(vl_cm) / CM_PER_DEG, abs(vr_cm) / CM_PER_DEG
        l0, r0 = L.encoder, R.encoder
        L.set_dps(md * sl)
        R.set_dps(md * sr)
        while True:
            dl, dr = abs(L.encoder - l0), abs(R.encoder - r0)
            if (dl + dr) / 2 >= (tl + tr) / 2:
                break
            w.advance(0.01)
        L.set_dps(0)
        R.set_dps(0)
        w.advance(STOP_TIME)

    for st in to_world(kind, steps):
        if st[0] == "S":
            run_wheels(st[1], st[1], DRIVE_DPS if st[1] > 0 else SLOW_DPS)
        else:
            _, Rr, ang = st
            a = math.radians(ang)
            vl, vr = a * (Rr - HT), a * (Rr + HT)
            run_wheels(vl, vr, SPIN_DPS if abs(Rr) < HT else DRIVE_DPS)
    t_man = w.t - t0
    run_wheels(20, 20, DRIVE_DPS)            # drive on into the branch
    return w.min_clear, t_man


def main():
    fam = families()
    jobs = []
    for kind in ("right", "left"):
        for name, cands in fam.items():
            for steps in cands:
                jobs.append((kind, name, steps, (0.0,)))            # centred in the street
                jobs.append((kind, name, steps, (-3.0, 3.0, 6.0)))  # allowed to sit off-centre
    with Pool() as pool:
        res = pool.map(evaluate, jobs)

    for kind in ("right", "left"):
        print("\n" + "=" * 100)
        print("%s CORNER  (p = axle vs corner-tile middle along the street, - = before it; "
              "l = sideways, + = toward the outside)" % kind.upper())
        print("%-30s %-48s %6s %6s %6s %5s %5s  %s" % ("strategy", "best manoeuvre", "p", "l", "clear",
                                                   "WORST", "time", "ends in branch (off/heading)"))
        for name in fam:
            for centred in (True, False):
                rs = [r for r in res if r["kind"] == kind and r["family"] == name
                      and ((r["l"] == 0.0) == centred if centred else True)]
                if centred:
                    rs = [r for r in rs if r["l"] == 0.0]
                b = max(rs, key=lambda r: (r["robust"], r["clear"], -r["time"]))
                print("%-30s %-48s %6.1f %6.1f %6.1f %5.1f %4.1fs  %+.1f cm / %+.1f°" % (
                    name + ("" if centred else " (off-centre)"), fmt_steps(b["steps"]), b["p"], b["l"],
                    b["clear"], b["robust"], b["time"], b["end_offset"], b["end_head"]))

    import json
    with open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "out", "turn_study.json"), "w") as f:
        json.dump(res, f, indent=1)


if __name__ == "__main__":
    main()
