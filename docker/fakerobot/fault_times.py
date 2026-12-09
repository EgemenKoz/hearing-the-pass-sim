#!/usr/bin/env python3
"""Reaction of the controller to the injected faults of a fake-robot run (SYNTHETIC).

    python3 docker/fakerobot/fault_times.py logs/fakerobot_SYNTHETIC_<scenario> [...]

For every "FAULT ... starts at t=" line of fake_robot.log: the first safety_stop / abort event
after it, the time until the TRUE robot is at rest, the distance and heading change in between.
MODEL ESTIMATE of a simulated drive (fake_core.DriveModel), not a measurement.
"""
import csv
import json
import math
import os
import re
import sys

import numpy as np

for d in sys.argv[1:]:
    print("== %s (SYNTHETIC)" % d)
    tr = list(csv.DictReader(open(os.path.join(d, "rec", "SYNTHETIC_truth.csv"))))
    t = np.array([float(r["t"]) for r in tr])
    rx = np.array([float(r["rx"]) for r in tr])
    ry = np.array([float(r["ry"]) for r in tr])
    yaw = np.unwrap(np.array([float(r["ryaw"]) for r in tr]))
    v = np.array([float(r["v"]) for r in tr])
    evs = [json.loads(ln)["ev"] for ln in open(os.path.join(d, "rec", "SYNTHETIC_events.jsonl"))]
    stops = [(float(e["t"]), e["event"], e.get("reason")) for e in evs
             if e.get("event") in ("safety_stop", "abort")]
    for ln in open(os.path.join(d, "fake_robot.log"), errors="replace"):
        m = re.search(r"FAULT (\w+) starts at t=([0-9.]+)", ln)
        if not m:
            continue
        what, t0 = m.group(1), float(m.group(2))
        nxt = [s for s in stops if s[0] >= t0 - 0.05]
        k = np.where((t >= t0) & (np.abs(v) < 0.02))[0]
        t_rest = t[k[0]] if k.size else float("nan")
        f = lambda a, q: float(np.interp(q, t, a))  # noqa: E731
        line = "  %-18s" % what
        if nxt:
            line += " -> %s(%s) after %.2f s" % (nxt[0][1], nxt[0][2], nxt[0][0] - t0)
        else:
            line += " -> NO safety_stop / abort event"
        if math.isfinite(t_rest):
            line += "; true robot at rest %.2f s after the fault, %.2f m further, heading " \
                    "change %+.1f deg, lateral %+.2f m" % (
                        t_rest - t0, f(rx, t_rest) - f(rx, t0),
                        math.degrees(f(yaw, t_rest) - f(yaw, t0)), f(ry, t_rest) - f(ry, t0))
        else:
            line += "; robot never came to rest in the recording"
        print(line)
