#!/usr/bin/env python3
"""
Turn calibration for the REBUILT robot (turret_map11.py / phase11.py; track 17 cm; left wheel B,
right wheel D). One test per run:

    python3 turn_calibrate11.py wheel   # motor B (left) alone forward 1 s, pause, motor D (right) alone forward 1 s
                                        # -> both should push the robot FORWARD, else MOTOR_DIRECTION is wrong
    python3 turn_calibrate11.py spin    # spin 90 deg RIGHT in place, pause 5 s, spin 90 deg LEFT back
    python3 turn_calibrate11.py spin 70 # same with another angle (the corner turn spins 70 then 20 deg)
    python3 turn_calibrate11.py spin 70 leftfirst   # LEFT first, then RIGHT back
    python3 turn_calibrate11.py arc     # arc of radius 30 cm, 90 deg to the RIGHT (the corner-turn arc)
    python3 turn_calibrate11.py straight [speed]   # drive 100 cm straight (default 150 deg/s)

Uses the same software wheel control and speeds as turret_map.py, so what you measure is
what the mapping script does. Prints and logs (turn_calibrate11_log.csv) the wheel encoders:
commanded, where the stop was commanded, and where the wheels really stopped (coast).
From your measured angle: effective track = 2 x (average wheel travel) / (real angle in rad).
"""

import math
import signal
import sys
import time
from utils.brick import Motor, reset_brick

LEFT_MOTOR_PORT = "B"
RIGHT_MOTOR_PORT = "D"
MOTOR_DIRECTION = -1
STRAIGHT_KP = 2.0             # deg/s per wheel-degree of error, keeping the encoder ratio while driving straight
STRAIGHT_MAX_CORR = 10.0      # deg/s, biggest correction
DRIVE_TRIM = 0.0             # right wheel kept this fraction ahead (was 0.0045 before the right wheel play was fixed)
WHEEL_RADIUS = 2.10
SPIN_TRACK = 21.6             # cm, same starting guess as turret_map11.py (TO CALIBRATE): real angle =
                              # (wheel travel - SPIN_SLIP) / (SPIN_TRACK / 2)
SPIN_SLIP = 0.0               # cm of wheel travel lost per spin (TO CALIBRATE)
ARC_TRACK = 17.0              # cm, arcs (wheel centre to wheel centre on the rebuilt robot; to measure)
TRACK = ARC_TRACK
TURN_SPEED = 90               # deg/s, spins: same as turret_map.py TURN_SPEED
DRIVE_SPEED = 150             # deg/s, arcs: same as turret_map.py DRIVE_SPEED (corner arc + S-curves)
MIN_SPEED = 40
WHEEL_RAMP = 60.0
WHEEL_TEST_SPEED = 100        # deg/s, wheel check
ARC_R = 30.0

HT = ARC_TRACK / 2
SHT = SPIN_TRACK / 2
CM_PER_DEG = math.pi / 180 * WHEEL_RADIUS
left_motor = right_motor = None
log_file = None
t0 = time.time()


def on_sigterm(signum, frame):
    raise KeyboardInterrupt


def log(note, l=None, r=None):
    if l is None:
        l, r = encoders()
    line = "%.3f,%s,%s,%s" % (time.time() - t0, note, l, r)
    log_file.write(line + "\n")
    log_file.flush()


def encoders():
    return (MOTOR_DIRECTION * left_motor.get_encoder(), MOTOR_DIRECTION * right_motor.get_encoder())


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


def settle():
    """Wait until both wheels have stopped turning (encoders steady for 0.3 s)."""
    last = encoders()
    steady = 0.0
    t = time.time()
    while steady < 0.3 and time.time() - t < 3:
        time.sleep(0.05)
        now = encoders()
        steady = steady + 0.05 if now == last else 0.0
        last = now
    return last


def wheels(l_cm, r_cm, dps, label):
    """Same control as turret_map.py: ramp down over the last WHEEL_RAMP deg, stop within ~1 deg."""
    big = max(abs(l_cm), abs(r_cm))
    total = big / CM_PER_DEG
    kl, kr = l_cm / big, r_cm / big
    set_speeds(0, 0)
    time.sleep(0.05)
    e0 = settle()
    want = (l_cm / CM_PER_DEG, r_cm / CM_PER_DEG)
    log(f"{label} start, commanded wheel deg L {want[0]:+.1f} R {want[1]:+.1f}", *e0)
    t_start = time.time()
    timeout = total / dps * 2 + 1.5
    while time.time() - t_start < timeout:
        l, r = encoders()
        log(label, l, r)
        done = (abs(l - e0[0]) * abs(kl) + abs(r - e0[1]) * abs(kr)) / (kl * kl + kr * kr)
        rem = total - done
        if rem <= 1.0:
            break
        speed = max(MIN_SPEED, min(dps, dps * rem / WHEEL_RAMP))
        set_speeds(kl * speed, kr * speed)
        time.sleep(0.005)
    at_stop = encoders()
    set_speeds(0, 0)
    final = settle()
    dur = time.time() - t_start
    log(f"{label} stop commanded", *at_stop)
    log(f"{label} settled", *final)
    res = {
        "want": want,
        "at_stop": (at_stop[0] - e0[0], at_stop[1] - e0[1]),
        "final": (final[0] - e0[0], final[1] - e0[1]),
        "time": dur,
    }
    print(f"{label}: commanded wheel deg L {want[0]:+.1f} R {want[1]:+.1f} | at stop command "
          f"L {res['at_stop'][0]:+d} R {res['at_stop'][1]:+d} | after coast L {res['final'][0]:+d} "
          f"R {res['final'][1]:+d} (coast L {res['final'][0] - res['at_stop'][0]:+d} "
          f"R {res['final'][1] - res['at_stop'][1]:+d}) | {dur:.1f} s", flush=True)
    return res


def spin_report(label, res, sign):
    """sign: -1 for a right spin, +1 for left. Angle the encoders say the robot turned."""
    l, r = res["final"]
    avg = (abs(l) + abs(r)) / 2 * CM_PER_DEG
    ang = math.degrees(max(0.0, avg - SPIN_SLIP) / (SPIN_TRACK / 2)) * (1 if r > l else -1)
    print(f"  {label}: model says {ang:+.1f} deg (track {SPIN_TRACK} + slip {SPIN_SLIP}) "
          f"(average wheel travel {avg:.2f} cm). Measure the REAL angle: "
          f"effective track = 2 x {avg:.2f} / (real angle in radians).", flush=True)


def test_wheel():
    s0 = encoders()
    print("Motor A (should be the LEFT wheel) forward 1 s ...", flush=True)
    log("A forward")
    left_motor.set_dps(MOTOR_DIRECTION * WHEEL_TEST_SPEED)
    time.sleep(1.0)
    left_motor.set_dps(0)
    log("A stopped")
    time.sleep(1.5)
    print("Motor D (should be the RIGHT wheel) forward 1 s ...", flush=True)
    log("D forward")
    right_motor.set_dps(MOTOR_DIRECTION * WHEEL_TEST_SPEED)
    time.sleep(1.0)
    right_motor.set_dps(0)
    log("D stopped")
    l, r = settle()
    print(f"Done. Encoder change (forward = +): A {l - s0[0]:+d} deg, D {r - s0[1]:+d} deg", flush=True)


def test_spin():
    deg = float(sys.argv[2]) if len(sys.argv) > 2 else 90.0
    left_first = len(sys.argv) > 3 and sys.argv[3] == "leftfirst"
    a = math.radians(deg)
    travel = a * SHT + SPIN_SLIP
    print(f"  wheel travel {travel:.2f} cm each (model: {deg:g} deg x {SPIN_TRACK}/2 + {SPIN_SLIP} slip)", flush=True)
    order = [("LEFT", -1), ("RIGHT", 1)] if left_first else [("RIGHT", 1), ("LEFT", -1)]
    for i, (name, s) in enumerate(order):
        print(f"Spin {deg:g} deg {name}{' back' if i else ''} ...", flush=True)
        res = wheels(s * travel, -s * travel, TURN_SPEED, "spin-" + name.lower())
        spin_report(name.lower() + " spin", res, -s)
        if i == 0:
            print("Pausing 5 s: mark / measure the heading now.", flush=True)
            time.sleep(5)


def test_straight():
    """Both wheels at the same commanded speed for 100 cm. Measure how far it ends up sideways."""
    speed = float(sys.argv[2]) if len(sys.argv) > 2 else 150.0
    dist = 100.0
    print(f"Straight {dist:.0f} cm at {speed:g} deg/s (right wheel kept {DRIVE_TRIM * 100:.2f}% ahead) ...", flush=True)
    set_speeds(0, 0)
    time.sleep(0.05)
    e0 = settle()
    log(f"straight start, {dist} cm at {speed} deg/s", *e0)
    target = dist / CM_PER_DEG
    t_start = time.time()
    while time.time() - t_start < target / speed * 2 + 2:
        drive_straight(speed, e0)
        l, r = encoders()
        log("straight", l, r)
        if ((l - e0[0]) + (r - e0[1])) / 2 >= target:
            break
        time.sleep(0.01)
    set_speeds(0, 0)
    l, r = settle()
    dl, dr = l - e0[0], r - e0[1]
    log("straight settled", l, r)
    print(f"Wheel encoders: left {dl:+d} deg, right {dr:+d} deg (wanted right = left x {1 + DRIVE_TRIM:.4f} = "
          f"{dl * (1 + DRIVE_TRIM):+.0f}; difference {dr - dl:+d} deg = "
          f"{(dr - dl) * CM_PER_DEG:+.2f} cm; the encoders say it turned "
          f"{math.degrees((dr - dl) * CM_PER_DEG / TRACK):+.1f} deg).", flush=True)
    print("Measure: how far the axle midpoint ended up to the LEFT or RIGHT of the straight line, "
          "and the final angle.", flush=True)


def test_arc():
    a = math.radians(90)
    r_left = -ARC_R                       # centre of the arc 30 cm to the RIGHT
    l_cm, r_cm = -a * (r_left - HT), -a * (r_left + HT)   # turning right = negative angle
    print(f"Arc radius {ARC_R} cm, 90 deg RIGHT: expected end ~{ARC_R:.0f} cm forward and "
          f"{ARC_R:.0f} cm to the right of the start (axle centre), facing right.", flush=True)
    res = wheels(l_cm, r_cm, DRIVE_SPEED, "arc-right")
    l, r = res["final"]
    ang = math.degrees((r - l) * CM_PER_DEG / TRACK)
    print(f"  encoders say {ang:+.1f} deg with TRACK {TRACK} cm "
          f"(outer wheel {abs(l) * CM_PER_DEG:.1f} cm, inner {abs(r) * CM_PER_DEG:.1f} cm). "
          f"Measure the real angle and where the axle centre ended up.", flush=True)


def main():
    global left_motor, right_motor, log_file
    tests = {"wheel": test_wheel, "spin": test_spin, "arc": test_arc, "straight": test_straight}
    if len(sys.argv) not in (2, 3, 4) or sys.argv[1] not in tests:
        print("usage: python3 turn_calibrate11.py wheel|spin [deg] [leftfirst]|arc   (no motors started)")
        return 2
    if len(sys.argv) == 4 and sys.argv[3] != "leftfirst":
        print("the only option after the angle is 'leftfirst'. No motors started.")
        return 2
    if len(sys.argv) >= 3:
        try:
            deg = float(sys.argv[2])
        except ValueError:
            deg = -1
        if sys.argv[1] == "straight":
            if not 50 <= deg <= 300:
                print("straight speed must be 50-300 deg/s. No motors started.")
                return 2
        elif sys.argv[1] != "spin" or not 5 <= deg <= 180:
            print("only 'spin' takes an angle (5-180 deg) and 'straight' a speed. No motors started.")
            return 2
    signal.signal(signal.SIGTERM, on_sigterm)
    left_motor = Motor(LEFT_MOTOR_PORT)
    right_motor = Motor(RIGHT_MOTOR_PORT)
    log_file = open("turn_calibrate11_log.csv", "a")
    log_file.write("time,note,left_enc,right_enc\n")
    log("=== test " + sys.argv[1])
    try:
        tests[sys.argv[1]]()
    except KeyboardInterrupt:
        print("Stopped.", flush=True)
    finally:
        try:
            set_speeds(0, 0)
        finally:
            reset_brick()
            log_file.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
