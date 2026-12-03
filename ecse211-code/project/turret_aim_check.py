#!/usr/bin/env python3
"""
Turret aim check. Only the turret (motor C) moves: the wheel motors are never created.

    python3 turret_aim_check.py [wall_ahead_cm]

wall_ahead_cm (optional): distance from the wheel axle to the wall straight ahead, measured
by hand. The script then prints what the sensor should read.

Place the robot in the street with the turret pointing straight ahead by hand.
Uses turret_map.py's own turret control and wall sweep, so it checks what the mapping does:
  1. Start-up sweep across both side walls -> how far the turret's "0" is from straight ahead.
  2. Left / right side readings at +/-90 -> how far off-centre the robot is, sensor face offset.
  3. Readings ahead, from 30 deg right to 30 deg left in 5 deg steps (corrected zero), to see
     where the beam really finds the wall ahead and where it catches a side wall instead.
  4. Turret back to the corrected zero, and the reading ahead there.
Prints everything; every reading also goes to turret_aim_log.csv.
"""

import signal
import sys
import time
from utils.brick import Motor, EV3UltrasonicSensor, reset_brick
import turret_map as tm

AHEAD_ANGLES = list(range(-30, 31, 5))      # deg, + = left
N = 7                                       # readings per median


def on_sigterm(signum, frame):
    raise KeyboardInterrupt


def main():
    wall_ahead = None
    if len(sys.argv) > 2:
        print("usage: python3 turret_aim_check.py [wall_ahead_cm]   (no motors started)")
        return 2
    if len(sys.argv) == 2:
        try:
            wall_ahead = float(sys.argv[1])
        except ValueError:
            print("wall_ahead_cm must be a number. No motors started.")
            return 2
    signal.signal(signal.SIGTERM, on_sigterm)
    tm.turret = Motor(tm.TURRET_MOTOR_PORT)
    tm.us = EV3UltrasonicSensor(tm.US_SENSOR_PORT)
    tm.log_file = open("turret_aim_log.csv", "w")
    tm.log_file.write("time,phase,pos_cm,turret_cmd_deg,turret_actual_deg,reading_cm,note\n")
    try:
        t0 = time.time()
        while tm.us.get_cm() is None and time.time() - t0 < 5:
            time.sleep(0.1)
        tm.turret.reset_encoder()               # turret must point straight ahead now

        # 0. reading straight ahead before anything moves (where you aimed it by hand)
        d_hand = tm.us_median(N)
        tm.log("ahead-by-hand", 0, 0, d_hand)
        print(f"Ahead, as aimed by hand: {d_hand:.1f} cm", flush=True)

        # 1. same start-up sweep as turret_map.py
        al, dl = tm.sweep_wall(90)
        ar, dr = tm.sweep_wall(-90)
        if al is not None and ar is not None:
            err = (al + ar) / 2
            print(f"Sweep: left wall closest at {al:+.1f} deg ({dl:.1f} cm), right wall at {ar:+.1f} deg "
                  f"({dr:.1f} cm) -> turret zero is {err:+.1f} deg off "
                  f"({'would be corrected' if abs(err) <= tm.ZERO_MAX else 'too big, mapping would ignore it'})",
                  flush=True)
            if abs(err) <= tm.ZERO_MAX:
                tm.turret_zero += err
            tm.log("turret-zero", 0, "", "", "walls at %s / %s -> %.1f deg" % (al, ar, err))
        else:
            print(f"Sweep: could not find both side walls (left {al}, right {ar}): zero NOT corrected", flush=True)

        # 2. side readings at +/-90 (corrected zero), like the mapping start
        l0 = tm.look(90, 0, "left", n=N)
        r0 = tm.look(-90, 0, "right", n=N)
        centre = (l0 + r0) / 2
        face = max(0.0, min(tm.FACE_MAX, tm.TILE / 2 - centre))
        print(f"Sides: left {l0:.1f} cm, right {r0:.1f} cm -> robot is {(r0 - l0) / 2:+.1f} cm LEFT of centre "
              f"(- = right), sensor face {face:.1f} cm out from the pivot", flush=True)

        # 3. ahead fan
        if wall_ahead is not None:
            expect = wall_ahead - tm.US_AHEAD - face
            print(f"Wall ahead {wall_ahead:.1f} cm from the axle -> straight ahead should read ~{expect:.1f} cm",
                  flush=True)
        print("Ahead fan (deg, + = left : reading cm):", flush=True)
        for a in AHEAD_ANGLES:
            d = tm.look(a, 0, "fan", n=N)
            print(f"  {a:+3d} : {d:6.1f}", flush=True)

        # 4. back to zero
        d0 = tm.look(0, 0, "ahead-final", n=N)
        print(f"Ahead at the corrected zero: {d0:.1f} cm", flush=True)
        print("Done. Readings saved in turret_aim_log.csv", flush=True)
    except KeyboardInterrupt:
        print("Stopped.", flush=True)
    finally:
        try:
            tm.turret.set_dps(0)
        finally:
            reset_brick()
            tm.log_file.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
