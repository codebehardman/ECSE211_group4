#!/usr/bin/env python3
"""
Optimise multi-step corner manoeuvres (random search + local refinement), then
check how much start error each one tolerates and run it with motor lag and
wheel mismatch.

    python3 sim/turn_opt.py
"""

import itertools
import math
import os
import random
import sys
from multiprocessing import Pool

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import turn_study as TS                # noqa: E402

HT = TS.HT
COAST_COMP = True

# family -> (number of turning moves, straight moves between them)
FAMILIES = {
    "1 move (arc/pivot/spin)": 1,
    "2 moves (turn, straight, turn)": 2,
    "3 moves (turn, straight, turn, straight, turn)": 3,
}


def build(x, n):
    """x = [p, l, r1, a1, d1, r2, a2, d2, r3]; last angle = 90 - sum of the others."""
    p, l = x[0], x[1]
    steps, used, i = [], 0.0, 2
    for k in range(n):
        r = x[i]
        if k < n - 1:
            a = x[i + 1]
            d = x[i + 2]
            i += 3
            steps.append(("A", r, a))
            used += a
            if abs(d) > 0.2:
                steps.append(("S", d))
        else:
            steps.append(("A", r, 90 - used))
    return p, l, steps


BOUNDS_HEAD = [(-32, -6), (-5, 5)]
BOUND_MOVE = [(0, 30), (5, 85), (-25, 25)]       # r, angle, straight after
BOUND_LAST = [(0, 30)]


def bounds(n):
    return BOUNDS_HEAD + BOUND_MOVE * (n - 1) + BOUND_LAST


def valid(x, n):
    p, l, steps = build(x, n)
    last = steps[-1][2]
    return -30 <= last <= 90


def score(x, n, kind="right"):
    if not valid(x, n):
        return -99
    p, l, steps = build(x, n)
    c, _ = TS.sweep(kind, TS.start_pose(kind, p, l), steps)
    return c


def robust_score(x, n, ep, el, eh, kind="right"):
    p, l, steps = build(x, n)
    worst = float("inf")
    for dp, dl, dh in itertools.product((-ep, 0, ep), (-el, 0, el), (-eh, 0, eh)):
        c, _ = TS.sweep(kind, TS.start_pose(kind, p + dp, l + dl, dh), steps)
        worst = min(worst, c)
    return worst


def optimise(args):
    n, seed = args
    rng = random.Random(seed)
    b = bounds(n)
    best_x, best = None, -1e9
    for _ in range(250):                           # random starts
        x = [rng.uniform(lo, hi) for lo, hi in b]
        s = score(x, n)
        if s > best:
            best, best_x = s, x
    step = [(hi - lo) / 8 for lo, hi in b]
    for it in range(900):                          # local refinement
        x = [min(hi, max(lo, v + rng.gauss(0, st))) for v, st, (lo, hi) in zip(best_x, step, b)]
        s = score(x, n)
        if s > best:
            best, best_x = s, x
        if it % 150 == 149:
            step = [st * 0.6 for st in step]
    # final: prefer robustness to a 1 cm / 1 deg start error
    return n, best, best_x


def main():
    jobs = [(n, seed) for n in FAMILIES.values() for seed in range(8)]
    with Pool() as pool:
        res = pool.map(optimise, jobs)
    picks = {}
    for name, n in FAMILIES.items():
        cands = sorted([r for r in res if r[0] == n], key=lambda r: -r[1])[:4]
        # among the top few, keep the one most robust to 1 cm / 1 deg
        scored = [(robust_score(x, n, 1, 1, 1), s, x) for _, s, x in cands]
        scored.sort(key=lambda t: (-t[0], -t[1]))
        picks[name] = (n, scored[0][2], scored[0][1])

    print("Best manoeuvres for a RIGHT corner (left corner is the mirror image: same numbers).")
    print("p = axle vs corner-tile middle along the street (- = before it); l = sideways (+ = toward the outside)")
    print("Clearance = closest the body gets to any wall, including the approach and 20 cm into the branch.\n")
    hdr = "%-48s %-62s %6s | %5s %5s %5s %5s | %5s" % (
        "strategy", "manoeuvre", "p / l", "exact", "±1cm", "±2cm", "±3cm", "time")
    print(hdr)
    print("-" * len(hdr))
    rows = []
    for name, (n, x, s) in picks.items():
        p, l, steps = build(x, n)
        steps = [(st[0], round(st[1], 1)) if st[0] == "S" else (st[0], round(st[1], 1), round(st[2], 1))
                 for st in steps]
        r1 = robust_score(x, n, 1, 1, 1)
        r2 = robust_score(x, n, 2, 2, 2)
        r3 = robust_score(x, n, 3, 3, 2)
        t = TS.man_time(steps)
        rows.append((name, p, l, steps, s, r1, r2, r3, t))
        print("%-48s %-62s %4.1f/%4.1f | %5.1f %5.1f %5.1f %5.1f | %4.1fs" % (
            name, TS.fmt_steps(steps), p, l, s, r1, r2, r3, t))

    print("\n'±1cm' etc = worst clearance when the start is off by that much along AND sideways "
          "(and ±1/±2/±2 deg heading).")

    # dynamic check: motor lag + wheel mismatch + start errors of +/-1 cm, 20 seeds, both corners
    print("\nWith motor lag, ±1% wheel mismatch and start errors (20 runs each corner):")
    for name, p, l, steps, *_ in rows:
        for err in (1.0, 2.0):
            res = []
            for kind in ("right", "left"):
                for seed in range(20):
                    res.append(run_dyn(kind, p, l, steps, seed, err))
            clears = [c for c, _ in res]
            times = [t for _, t in res]
            print("  %-48s start error ±%.0f cm: min clearance %5.1f cm, touched in %2d/40 runs, time %.1f-%.1f s"
                  % (name, err, min(clears), sum(1 for c in clears if c <= 0), min(times), max(times)))


def run_dyn(kind, p, l, steps, seed, err):
    rng = random.Random(seed * 7 + 1)
    import world as W
    from utils import brick
    pose = TS.start_pose(kind, p + rng.uniform(-err, err), l + rng.uniform(-err, err),
                         rng.uniform(-err, err))
    w = W.World(TS.boxes(kind), pose, seed)
    brick.WORLD = w
    L, R = brick.Motor(W.LEFT_PORT), brick.Motor(W.RIGHT_PORT)
    md = W.MOTOR_DIRECTION
    best = [w.clearance()]

    def adv(dt):
        w.advance(dt)
        best[0] = min(best[0], w.clearance())

    def wheels(vl_cm, vr_cm, dps_fast):
        big = max(abs(vl_cm), abs(vr_cm))
        if big < 1e-6:
            return
        tl, tr = abs(vl_cm) / TS.CM_PER_DEG, abs(vr_cm) / TS.CM_PER_DEG
        l0, r0 = L.encoder, R.encoder
        L.set_dps(md * vl_cm / big * dps_fast)
        R.set_dps(md * vr_cm / big * dps_fast)
        # stop early by the distance the wheels coast after set_dps(0) (~speed x motor lag)
        coast = dps_fast * W.MOTOR_TAU * (tl + tr) / 2 / max(tl, tr) if COAST_COMP else 0.0
        while (abs(L.encoder - l0) + abs(R.encoder - r0)) / 2 < (tl + tr) / 2 - coast:
            adv(0.01)
        L.set_dps(0)
        R.set_dps(0)
        adv(TS.STOP_TIME)

    t0 = w.t
    for st in TS.to_world(kind, steps):
        if st[0] == "S":
            wheels(st[1], st[1], TS.DRIVE_DPS if st[1] > 0 else TS.SLOW_DPS)
        else:
            _, Rr, ang = st
            a = math.radians(ang)
            wheels(a * (Rr - HT), a * (Rr + HT), TS.SPIN_DPS if abs(Rr) < HT else TS.DRIVE_DPS)
    t = w.t - t0
    wheels(20, 20, TS.DRIVE_DPS)
    return best[0], t


if __name__ == "__main__":
    main()
