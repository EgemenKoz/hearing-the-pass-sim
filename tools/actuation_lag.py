#!/usr/bin/env python3
"""Drive lag from a measure_robot_speed.py CSV (columns t_rel, cmd_v, odom_v): the time shift
that best aligns the odometry speed with the commanded speed (least squares over the ramp-up
and braking), plus the 10 % / 63 % rise times after the first non-zero command.

  python tools/actuation_lag.py logs/speed_*.csv

Use the shift as robot.actuation_lag_s (docs/raporlar/ROBOT_OLCUM_LISTESI.md item 1).
"""
import csv
import sys

import numpy as np


def load(path):
    t, c, o = [], [], []
    with open(path) as f:
        for r in csv.DictReader(f):
            if r["cmd_v"] == "" or r["odom_v"] == "":
                continue
            t.append(float(r["t_rel"]))
            c.append(float(r["cmd_v"]))
            o.append(float(r["odom_v"]))
    return np.array(t), np.array(c), np.array(o)


def best_shift(t, c, o, max_shift=1.0, step=0.01):
    """Lag L minimising sum (odom(t) - cmd(t - L))^2 over the samples."""
    best = (None, np.inf)
    for L in np.arange(0.0, max_shift + 1e-9, step):
        shifted = np.interp(t - L, t, c, left=0.0)
        err = float(np.mean((o - shifted) ** 2))
        if err < best[1]:
            best = (float(L), err)
    return best


def rise_times(t, c, o):
    i0 = int(np.argmax(c > 1e-3))
    t0 = t[i0]
    v_ref = float(c.max())
    out = {}
    for frac in (0.10, 0.63):
        # time for odom to reach frac of the command it is following (ramp-aware: compare with
        # the command at the same time) -> use plain threshold of the cruise speed
        k = np.nonzero(o >= frac * v_ref)[0]
        kc = np.nonzero(c >= frac * v_ref)[0]
        if len(k) and len(kc):
            out[frac] = (float(t[k[0]] - t0), float(t[k[0]] - t[kc[0]]))
    return out


def main():
    for path in sys.argv[1:]:
        t, c, o = load(path)
        if len(t) < 10:
            print("%s: too few rows" % path)
            continue
        L, err = best_shift(t, c, o)
        print("%s" % path)
        print("  cruise cmd %.3f m/s, odom max %.3f m/s, %d rows, %.1f s"
              % (c.max(), o.max(), len(t), t[-1] - t[0]))
        print("  best time shift odom vs command: %.2f s (rms error %.3f m/s)" % (L, err ** 0.5))
        for frac, (since_start, behind_cmd) in sorted(rise_times(t, c, o).items()):
            print("  odom reaches %2.0f%% of cruise %.2f s after the first command, "
                  "%.2f s after the command did" % (frac * 100, since_start, behind_cmd))


if __name__ == "__main__":
    main()
