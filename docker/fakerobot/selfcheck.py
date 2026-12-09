#!/usr/bin/env python3
"""Offline self-check of the fake RS-16 (no ROS): feed fake_core scans straight into
hearing_pass.lidar.PersonTracker and compare with the simulated truth.

    python3 docker/fakerobot/selfcheck.py [--body cylinder|human] [--v-robot 0.55] [--v-h 0.35]

MODEL ESTIMATE / SYNTHETIC: the numbers describe the fake world, not the robot. Writes nothing.
"""
import argparse
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, "..", ".."))
sys.path.insert(0, os.path.join(REPO, "src"))
sys.path.insert(0, HERE)

import fake_core as fc  # noqa: E402
from hearing_pass.config import load_config  # noqa: E402
from hearing_pass.lidar import (PersonTracker, TrackerParams, cloud_to_xyz,  # noqa: E402
                                field_layout)


class Walker(object):
    """Straight walker with an optional lateral step (stand-in for PersonSim here)."""

    def __init__(self, v, x0=1.0, y_step=0.0, t_step=1e9):
        self.v, self.x0, self.y_step, self.t_step = v, x0, y_step, t_step

    def state(self, t):
        u = min(max((t - self.t_step) / 1.0, 0.0), 1.0)
        s = 10 * u ** 3 - 15 * u ** 4 + 6 * u ** 5
        return self.x0 + self.v * t, self.y_step * s, self.v, 0.0


def run(body, v_robot, v_h, layout, noise, robot_y=0.0, verbose=True):
    cfg = load_config()
    drive = fc.DriveModel(lag_s=0.0, tau_s=0.0, v_max=2.0)
    world = fc.World(cfg, drive, body=body)
    world.set_person(Walker(v_h, x0=1.0, y_step=0.25, t_step=3.0))
    world.robot[1] = robot_y
    lidar = fc.Rs16Model(noise_sd=noise)
    params = TrackerParams.from_config(cfg)
    tr = PersonTracker(params)
    mount = (params.mount.x, params.mount.y, params.mount.z, params.mount.yaw)
    t, dt, next_scan = 0.0, 0.005, 0.2
    ex, ey, wy, wyaw, n_scan, n_person, n_wall = [], [], [], [], 0, 0, 0
    while t < 14.0:
        drive.command(t - 1.0, v_robot, 0.0)
        world.step(t)
        if t >= next_scan:
            next_scan += 0.1
            xyz, ring, tp = lidar.scan(t, world, mount)
            data, fields, step = fc.pack_cloud(xyz, ring, tp, layout)
            lay = field_layout(fields)
            pts = cloud_to_xyz(data, step, lidar.n_cols, lidar.n_rings,
                               offsets=(lay["x"][0], lay["y"][0], lay["z"][0]))
            res = tr.process(pts, t, robot_pose=tuple(world.robot), robot_pose_age=0.05)
            n_scan += 1
            rx, ry, ryaw = world.robot
            px, py = world.person[0], world.person[1]
            if abs(px - rx) > 6.0:
                continue
            if res["person"] is not None:
                n_person += 1
                c, s = math.cos(ryaw), math.sin(ryaw)
                bx = c * (px - rx) + s * (py - ry)
                by = -s * (px - rx) + c * (py - ry)
                ex.append(res["person"][0] - bx)
                ey.append(res["person"][1] - by)
            w = res["wall"]
            if w is not None and w.ok and w.quality >= params.wall_q_min:
                n_wall += 1
                wy.append(w.y - ry)
                wyaw.append(w.yaw - ryaw)
        t += dt
    ex, ey = np.array(ex), np.array(ey)

    def st(a):
        if a.size == 0:
            return "n=0"
        return "mean %+.3f  sd %.3f  |e| mean %.3f  p95 %.3f  max %.3f" % (
            a.mean(), a.std(), np.abs(a).mean(), np.percentile(np.abs(a), 95), np.abs(a).max())

    if verbose:
        print("body=%s v_robot=%.2f v_h=%.2f layout=%s noise=%.3f robot_y=%+.2f: scans %d, "
              "person %d, wall %d" % (body, v_robot, v_h, layout, noise, robot_y, n_scan,
                                      n_person, n_wall))
        print("  person error in base_link vs truth AT THE CLOUD STAMP (scan end) [m]:")
        print("    longitudinal (x): " + st(ex))
        print("    lateral      (y): " + st(ey))
        print("  wall fit error: y " + st(np.array(wy)) + " | yaw [rad] " + st(np.array(wyaw)))
    return ex, ey


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--body", default=None)
    ap.add_argument("--v-robot", type=float, default=0.55)
    ap.add_argument("--v-h", type=float, default=0.35)
    ap.add_argument("--noise", type=float, default=0.02)
    a = ap.parse_args()
    print(fc.SYNTHETIC_NOTE)
    for body in ([a.body] if a.body else ["cylinder", "human"]):
        for layout in ("xyzi16", "pcl32", "xyzirt26"):
            run(body, a.v_robot, a.v_h, layout, a.noise)
        run(body, a.v_robot, a.v_h, "xyzi16", a.noise, robot_y=-0.5)
    return 0


if __name__ == "__main__":
    sys.exit(main())
