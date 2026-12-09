#!/usr/bin/env python3
"""Sample Gazebo's real-time factor from /clock: sim seconds per wall second, every --period
wall seconds; the last line is the running mean. /gazebo/reset_simulation sets the clock back
to 0, so intervals in which the sim time went backwards are skipped."""
import argparse
import signal
import sys
import time

import rospy
from rosgraph_msgs.msg import Clock

ap = argparse.ArgumentParser()
ap.add_argument("--period", type=float, default=5.0)
ap.add_argument("--duration", type=float, default=0.0, help="stop after this many wall s (0 = never)")
args = ap.parse_args()

last = {"sim": None}


def on_clock(m):
    last["sim"] = m.clock.to_sec()


rospy.init_node("rtf_probe", anonymous=True, disable_signals=True)
rospy.Subscriber("/clock", Clock, on_clock, queue_size=1)
tot_sim = tot_wall = 0.0
n = 0


def summary(*_):
    if tot_wall > 0:
        print("mean RTF %.3f over %.0f s wall (%d intervals)" % (tot_sim / tot_wall, tot_wall, n))
    sys.stdout.flush()
    sys.exit(0)


signal.signal(signal.SIGTERM, summary)
signal.signal(signal.SIGINT, summary)
w_prev = time.time()
s_prev = None
t_end = time.time() + args.duration if args.duration > 0 else None
while t_end is None or time.time() < t_end:
    time.sleep(args.period)
    w, s = time.time(), last["sim"]
    if s is not None and s_prev is not None and s >= s_prev:
        tot_sim += s - s_prev
        tot_wall += w - w_prev
        n += 1
        print("wall %.1f sim %.2f rtf %.3f" % (w, s, (s - s_prev) / (w - w_prev)))
        sys.stdout.flush()
    w_prev, s_prev = w, s
summary()
