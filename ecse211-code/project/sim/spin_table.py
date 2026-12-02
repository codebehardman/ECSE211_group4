#!/usr/bin/env python3
"""
For each sideways offset at a corner stop, find the spin angle (and where to start)
for the spin-then-arc corner turn that keeps the most clearance with +/-1 cm / +/-1 deg
start errors. Output feeds the SPIN_TABLE in turret_map.py.

    python3 sim/spin_table.py
"""
import itertools
import os
import sys
from multiprocessing import Pool

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import turn_study as TS    # noqa: E402

FWD, ARC_R = 3.0, 30.0


def robust(args):
    l, spin, p = args
    steps = [("A", 0, spin), ("S", FWD), ("A", ARC_R, 90 - spin)]
    worst = 9e9
    for dp, dl, dh in itertools.product((-1, 0, 1), (-1, 0, 1), (-1, 0, 1)):
        c, _ = TS.sweep("right", TS.start_pose("right", p + dp, l + dl, dh), steps)
        worst = min(worst, c)
        if worst < -4:
            break
    return l, spin, p, worst


def main():
    jobs = [(l, spin, -p) for l in range(-6, 7) for spin in range(30, 71, 4) for p in range(9, 18)]
    with Pool() as pool:
        res = pool.map(robust, jobs)
    print("l = offset toward the OUTSIDE of the turn (cm). Clearance with +/-1 cm and +/-1 deg start errors.")
    table = []
    for l in range(-6, 7):
        rs = [r for r in res if r[0] == l]
        b = max(rs, key=lambda r: (round(r[3], 1), -abs(r[2] + 12.5)))
        fixed = [r for r in rs if r[1] == 46 and r[2] == -12] or [(0, 0, 0, float("nan"))]
        table.append((l, b[1], -b[2], round(b[3], 1)))
        print(f"l={l:+d}: spin {b[1]} deg, start {-b[2]:.0f} cm before the corner middle -> {b[3]:+.1f} cm"
              f"   (spin 46 / 12 cm: {fixed[0][3]:+.1f})")
    print("TABLE =", [(l, s, p) for l, s, p, _ in table])


if __name__ == "__main__":
    main()
