#!/usr/bin/env python3
"""
Sensor-only reading (no motors): left light sensor (S1, EV3 colour), right light sensor (S2, NXT colour),
ultrasonic (S3). Prints medians and ranges for every mode / channel, to pick line thresholds.

    python3 light_read.py [label]      label goes in the printout and light_read_log.csv (e.g. floor, line)
"""

import sys
import time
from utils.brick import EV3ColorSensor, NXTColorSensor, EV3UltrasonicSensor, reset_brick, BrickPi3

N = 20


def ready(s, t=6.0):
    t0 = time.time()
    while s.get_status() != "VALID_DATA" and time.time() - t0 < t:
        time.sleep(0.05)
    return s.get_status() == "VALID_DATA"


def stats(vals):
    vals = sorted(v for v in vals if v is not None)
    if not vals:
        return "no data"
    return "median %s  (min %s, max %s)" % (vals[len(vals) // 2], vals[0], vals[-1])


def sample(fn, n=N, dt=0.03):
    out = []
    for _ in range(n):
        try:
            out.append(fn())
        except Exception:
            out.append(None)
        time.sleep(dt)
    return out


def main():
    label = sys.argv[1] if len(sys.argv) > 1 else "reading"
    log = open("light_read_log.csv", "a")
    rows = []
    try:
        # left: EV3, reflected red and RGB components
        left = EV3ColorSensor(1, mode="red")
        ready(left)
        red = sample(left.get_value)
        rows.append(("left EV3 red", red))
        left.set_mode("component")
        ready(left)
        time.sleep(0.2)
        comp = sample(left.get_value)
        for i, ch in enumerate("RGB"):
            rows.append(("left EV3 %s" % ch, [c[i] if isinstance(c, list) and len(c) > i else None for c in comp]))
        # right: NXT, LED red / green / blue (raw 0-1023, higher = brighter) and full colour
        right = NXTColorSensor(2)
        for name in ("NXT_COLOR_RED", "NXT_COLOR_GREEN", "NXT_COLOR_BLUE"):
            right.brick.set_sensor_type(right.port, getattr(BrickPi3.SENSOR_TYPE, name))
            time.sleep(0.3)
            ready(right)
            rows.append(("right NXT %s" % name.split("_")[-1].lower(), sample(right.get_value)))
        us = EV3UltrasonicSensor(3)
        ready(us)
        rows.append(("ultrasonic cm", sample(us.get_cm, 10, 0.2)))
        print("== %s ==" % label, flush=True)
        for name, vals in rows:
            print("  %-18s %s" % (name, stats(vals)), flush=True)
            log.write("%s,%s,%s\n" % (label, name, " ".join(str(v) for v in vals)))
    finally:
        reset_brick()
        log.close()


if __name__ == "__main__":
    main()
