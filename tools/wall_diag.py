#!/usr/bin/env python3
"""Why is the LiDAR wall fit quality low? Grabs N clouds from /rslidar_points (real master),
runs the tracker's own preprocessing + fit_walls, prints the quality factors per scan and saves
the base_link points of the last scan to --out (npz) for plotting.

  robot_session.sh shell, then: python3 tools/wall_diag.py [--n 5] [--out /tmp/wall_diag.npz]

Read-only: subscribes to one topic, publishes nothing.
"""
import argparse
import math
import os
import sys
import threading

import numpy as np
import rospy
from sensor_msgs.msg import PointCloud2

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "src"))
from hearing_pass.config import load_config  # noqa: E402
from hearing_pass.lidar import (PersonTracker, TrackerParams, cloud_to_xyz,  # noqa: E402
                                field_layout, fit_walls)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--n", type=int, default=5)
    ap.add_argument("--out", default="/tmp/wall_diag.npz")
    ap.add_argument("--topic", default="/rslidar_points")
    ap.add_argument("--width", type=float, default=None, help="corridor width (default: config)")
    a = ap.parse_args(rospy.myargv()[1:])
    cfg = load_config()
    params = TrackerParams.from_config(cfg)
    tr = PersonTracker(params)
    p = tr.p
    got = []
    done = threading.Event()

    def cb(msg):
        if done.is_set():
            return
        lay = field_layout(msg.fields)
        xyz = cloud_to_xyz(msg.data, msg.point_step, msg.width, msg.height, msg.row_step,
                           offsets=(lay["x"][0], lay["y"][0], lay["z"][0]),
                           datatypes=(lay["x"][1], lay["y"][1], lay["z"][1]),
                           is_bigendian=msg.is_bigendian)
        got.append(xyz)
        if len(got) >= a.n:
            done.set()

    rospy.init_node("wall_diag", anonymous=True)
    rospy.Subscriber(a.topic, PointCloud2, cb, queue_size=2)
    if not done.wait(20.0):
        sys.exit("only %d clouds in 20 s on %s" % (len(got), a.topic))
    W = a.width or p.corridor_width
    print("corridor.width %.2f  mount %s  z band %.2f..%.2f  wall_x_range %.1f  band %.2f"
          % (W, p.mount, p.z_min, p.z_max, p.wall_x_range, p.wall_band))
    for i, xyz in enumerate(got):
        pts, n_in = tr.preprocess(xyz)
        f = fit_walls(pts[:, :2], W, prior=None, band=p.wall_band,
                      x_range=(-p.wall_x_range, p.wall_x_range),
                      min_wall_points=p.min_wall_points, yaw_search=p.wall_yaw_search,
                      anchor=p.wall_anchor)
        d = f.as_dict()
        if f.ok:
            q_n = min(1.0, min(f.n_left or 10 ** 9, f.n_right or 10 ** 9) / (2.0 * p.min_wall_points))
            q_rms = max(0.0, 1.0 - (f.rms or 0) / 0.05)
            q_w = (max(0.0, 1.0 - abs(f.width - W) / 0.15) if f.width is not None else 0.5)
            q_par = (max(0.0, 1.0 - f.angle_diff / math.radians(5.0))
                     if f.angle_diff is not None else 1.0)
            print("scan %d: in=%d kept=%d  y=%.3f yaw=%.1fdeg W=%s nL=%d nR=%d rms=%.3f "
                  "angle_diff=%s  q=%.2f = n %.2f * rms %.2f * width %.2f * parallel %.2f"
                  % (i, n_in, pts.shape[0], f.y, math.degrees(f.yaw),
                     None if f.width is None else round(f.width, 3), f.n_left, f.n_right,
                     f.rms, None if f.angle_diff is None else round(math.degrees(f.angle_diff), 2),
                     f.quality, q_n, q_rms, q_w, q_par))
        else:
            print("scan %d: fit failed: %s" % (i, d))
    ys = []
    for xyz in got:
        pts, _ = tr.preprocess(xyz)
        f = fit_walls(pts[:, :2], W, band=p.wall_band, x_range=(-p.wall_x_range, p.wall_x_range),
                      min_wall_points=p.min_wall_points, yaw_search=p.wall_yaw_search,
                      anchor=p.wall_anchor)
        if f.ok:
            ys.append((f.y, math.degrees(f.yaw), f.quality, f.width or 0.0))
    if ys:
        y = np.array(ys)
        print("SUMMARY %d scans: y %.3f..%.3f (sd %.3f)  yaw %.1f..%.1f deg  q %.2f..%.2f "
              "(%.0f%% >= %.2f)  width %.3f..%.3f" % (
                  len(y), y[:, 0].min(), y[:, 0].max(), y[:, 0].std(), y[:, 1].min(),
                  y[:, 1].max(), y[:, 2].min(), y[:, 2].max(),
                  100.0 * (y[:, 2] >= p.wall_q_min).mean(), p.wall_q_min, y[:, 3].min(),
                  y[:, 3].max()))
    pts, _ = tr.preprocess(got[-1])
    np.savez_compressed(a.out, base=pts, raw=got[-1],
                        **{"raw_%02d" % i: xyz for i, xyz in enumerate(got)})
    print("saved %s" % a.out)


if __name__ == "__main__":
    main()
