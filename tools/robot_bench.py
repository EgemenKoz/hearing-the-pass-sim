#!/usr/bin/env python3
"""Bench test of the real-robot pipeline WITHOUT moving the robot.

Simulates the world the robot code sees, on a private ROS master, and drives the REAL
lidar_person_tracker.py + pass_controller.py (launch/experiment_robot.launch) through
a list of scenarios:

  - a fake RS-16 point cloud (/rslidar_points, frame rslidar): the two corridor walls, the
    end walls, the floor and a person cylinder, ray-cast from the simulated robot pose;
  - fake odometry (/odom): a unicycle that follows /cmd_vel with a first-order lag;
  - a scripted person: stands on the start line, starts walking after trial_start, reacts to
    message_onset with a lateral shift (or not), stops at the goal line;
  - trial requests on /hri/trial_request; events are read from /hri/events.

Run it ONLY against a private master (scripts in tools/robot_bench.sh do that:
ROS_MASTER_URI=http://localhost:11411). It refuses to run on the robot's real master
port 11311 unless --i-know-what-i-am-doing is given.

  tools/robot_bench.py --out /tmp/hthp_bench [--scenarios yield,no_yield,catch,...]

Prints one result line per scenario and a summary; exit code 0 when every scenario ended
with its expected outcome and no safety invariant was violated.
Python 3.8 / numpy 1.17 compatible (runs in the moborobo_nav container).
"""
import argparse
import json
import math
import os
import struct
import sys
import threading
import time

import numpy as np
import rospy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import String

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "src"))
from hearing_pass.config import load_config  # noqa: E402
from hearing_pass.geometry import rect_circle_distance  # noqa: E402

# scenario: person speed, lateral response (m, + = away from the robot side), expected outcomes
SCENARIOS = {
    "yield":      dict(type="robot", message="A", side="R", v_h=0.30, shift=0.35, latency=0.5,
                       expect=("completed", "incomplete")),
    "yield_L":    dict(type="robot", message="I", side="L", v_h=0.30, shift=0.35, latency=0.5,
                       expect=("completed", "incomplete")),
    "no_yield":   dict(type="robot", message="P", side="R", v_h=0.30, shift=0.0, latency=0.5,
                       expect=("safety_stop", "incomplete")),
    "fast":       dict(type="robot", message="I", side="R", v_h=1.00, shift=0.25, latency=0.5,
                       expect=("no_trigger", "incomplete")),
    "catch":      dict(type="catch", message="P", side="L", v_h=0.50, shift=0.0, latency=0.5,
                       expect=("catch_done",)),
    "lidar_lost": dict(type="robot", message="A", side="L", v_h=0.30, shift=0.35, latency=0.5,
                       drop_cloud_after_msg=1.0, expect=("safety_stop",)),
}


class World(object):
    def __init__(self, cfg, args):
        self.cfg = cfg
        g = cfg.get_path
        self.W = float(g("corridor.width"))
        self.behind = float(g("corridor.behind"))
        self.end_x = float(g("corridor.length")) - self.behind
        self.goal_x = float(g("corridor.goal_x"))
        self.rob_len, self.rob_w = float(g("robot.length")), float(g("robot.width"))
        self.start = (float(g("robot.start_x")), float(g("robot.start_y")))
        self.p_r = float(g("person.radius"))
        self.lidar = (float(g("tracking.lidar_x")), float(g("tracking.lidar_y")),
                      float(g("tracking.lidar_z")), float(g("tracking.lidar_yaw")))
        self.lag = args.lag
        self.lock = threading.Lock()
        self.cmd = (0.0, 0.0)
        self.reset_robot()
        self.odom_origin = (self.x, self.y, self.yaw)     # odom frame = robot pose at node start
        self.person = [float(g("corridor.start_x")), 0.0]
        self.person_v = 0.0
        self.person_target_y = 0.0
        self.person_vy = 0.0
        self.cloud_on = True
        az = np.radians(np.arange(0.0, 360.0, 0.4))
        el = np.radians(np.arange(-15.0, 15.1, 2.0))
        self.az, self.el = az, el
        self.rng = np.random.RandomState(1)

    def reset_robot(self):
        self.x, self.y, self.yaw = self.start[0], self.start[1], 0.0
        self.v = self.w = 0.0

    # ---------------------------------------------------------------- dynamics
    def step(self, dt):
        with self.lock:
            cv, cw = self.cmd
            a = 1.0 - math.exp(-dt / self.lag) if self.lag > 0 else 1.0
            self.v += (cv - self.v) * a
            self.w += (cw - self.w) * a
            self.yaw += self.w * dt
            self.x += self.v * math.cos(self.yaw) * dt
            self.y += self.v * math.sin(self.yaw) * dt
            px, py = self.person
            px = min(px + self.person_v * dt, self.goal_x) if self.person_v > 0 else px
            dy = self.person_target_y - py
            step_y = math.copysign(min(abs(dy), self.person_vy * dt), dy)
            self.person = [px, py + step_y]

    def odom_pose(self):
        ox, oy, oyaw = self.odom_origin
        dx, dy = self.x - ox, self.y - oy
        c, s = math.cos(-oyaw), math.sin(-oyaw)
        return dx * c - dy * s, dx * s + dy * c, self.yaw - oyaw

    # ---------------------------------------------------------------- lidar
    def cloud_points(self):
        with self.lock:
            rx, ry, ryaw = self.x, self.y, self.yaw
            px, py = self.person
        lx, ly, lz, lyaw = self.lidar
        ox = rx + lx * math.cos(ryaw) - ly * math.sin(ryaw)
        oy = ry + lx * math.sin(ryaw) + ly * math.cos(ryaw)
        ang = ryaw + lyaw + self.az                                   # world azimuth
        dx, dy = np.cos(ang), np.sin(ang)
        inf = np.full_like(ang, np.inf)
        cands = []                                                    # (t, height)
        half = self.W / 2.0
        with np.errstate(divide="ignore", invalid="ignore"):
            for wy in (half, -half):
                t = (wy - oy) / dy
                cands.append((np.where(t > 0, t, inf), 2.0))
            for wx in (-self.behind, self.end_x):
                t = (wx - ox) / dx
                cands.append((np.where(t > 0, t, inf), 2.0))
        fx, fy = ox - px, oy - py
        b = fx * dx + fy * dy
        c = fx * fx + fy * fy - self.p_r ** 2
        disc = b * b - c
        t = -b - np.sqrt(np.where(disc > 0, disc, 0.0))
        cands.append((np.where((disc > 0) & (t > 0), t, inf), 1.7))
        tan_e = np.tan(self.el)[:, None]                               # (16, 1)
        best = np.full((len(self.el), len(ang)), 30.0)
        for t_obj, h in cands:
            t2 = np.broadcast_to(t_obj[None, :], best.shape)
            z = lz + t2 * tan_e
            ok = np.isfinite(t2) & (z >= 0.0) & (z <= h)
            best = np.where(ok & (t2 < best), t2, best)
        with np.errstate(divide="ignore"):
            t_floor = np.where(tan_e < 0, lz / -tan_e, np.inf)
        t_floor = np.broadcast_to(t_floor, best.shape)
        best = np.minimum(best, t_floor)
        keep = best < 29.9
        r = best + self.rng.normal(0.0, 0.01, best.shape)
        a_rel = np.broadcast_to((lyaw + self.az)[None, :] - lyaw, best.shape)
        xs = (r * np.cos(a_rel))[keep]
        ys = (r * np.sin(a_rel))[keep]
        zs = (r * np.broadcast_to(tan_e, best.shape))[keep]
        return np.stack([xs, ys, zs], axis=1).astype(np.float32)


def make_cloud(pts, stamp):
    m = PointCloud2()
    m.header.stamp = stamp
    m.header.frame_id = "rslidar"
    m.height, m.width = 1, len(pts)
    m.fields = [PointField("x", 0, PointField.FLOAT32, 1), PointField("y", 4, PointField.FLOAT32, 1),
                PointField("z", 8, PointField.FLOAT32, 1),
                PointField("intensity", 12, PointField.FLOAT32, 1)]
    m.is_bigendian = False
    m.point_step, m.row_step = 16, 16 * len(pts)
    buf = np.zeros((len(pts), 4), dtype=np.float32)
    buf[:, :3] = pts
    buf[:, 3] = 50.0
    m.data = buf.tobytes()
    m.is_dense = True
    return m


class Bench(object):
    def __init__(self, args):
        self.args = args
        self.cfg = load_config(args.config or None)
        self.world = World(self.cfg, args)
        self.events = []
        self.ev_lock = threading.Lock()
        self.pub_cloud = rospy.Publisher("/rslidar_points", PointCloud2, queue_size=1)
        self.pub_odom = rospy.Publisher("/odom", Odometry, queue_size=5)
        self.pub_req = rospy.Publisher("/hri/trial_request", String, queue_size=1, latch=False)
        rospy.Subscriber("/cmd_vel", Twist, self.on_cmd, queue_size=5)
        rospy.Subscriber("/hri/events", String, self.on_event, queue_size=100)
        self.cmd_log = []
        self.scn = None

    def on_cmd(self, m):
        with self.world.lock:
            self.world.cmd = (m.linear.x, m.angular.z)
        self.cmd_log.append((rospy.get_time(), m.linear.x, m.angular.z))

    def on_event(self, m):
        try:
            e = json.loads(m.data)
        except ValueError:
            return
        with self.ev_lock:
            self.events.append(e)
        s = self.scn
        if s is None or e.get("trial_id") != s["trial_id"]:
            return
        name = e.get("event")
        if name == "trial_start":
            s["t_walk"] = rospy.get_time() + 1.0
        elif name == "message_onset":
            s["t_react"] = rospy.get_time() + s["latency"]
            if s.get("drop_cloud_after_msg") is not None:
                s["t_drop"] = rospy.get_time() + s["drop_cloud_after_msg"]

    def physics_loop(self):
        r = rospy.Rate(50)
        n = 0
        while not rospy.is_shutdown():
            w = self.world
            w.step(0.02)
            s = self.scn
            now = rospy.get_time()
            if s is not None:
                if s.get("t_walk") and now >= s["t_walk"]:
                    w.person_v = s["v_h"]
                if s.get("t_react") and now >= s["t_react"] and not s.get("reacted"):
                    s["reacted"] = True
                    away = 1.0 if s["side"] == "R" else -1.0       # R: robot at -y, person -> +y
                    w.person_target_y = away * s["shift"]
                    w.person_vy = max(abs(s["shift"]) / 1.0, 1e-3)
                if s.get("t_drop") and now >= s["t_drop"]:
                    w.cloud_on = False
                self.track_invariants(s)
            ox, oy, oyaw = w.odom_pose()
            o = Odometry()
            o.header.stamp = rospy.Time.now()
            o.header.frame_id, o.child_frame_id = "odom", "base_link"
            o.pose.pose.position.x, o.pose.pose.position.y = ox, oy
            o.pose.pose.orientation.z, o.pose.pose.orientation.w = math.sin(oyaw / 2), math.cos(oyaw / 2)
            o.twist.twist.linear.x, o.twist.twist.angular.z = w.v, w.w
            try:
                self.pub_odom.publish(o)
                n += 1
                if n % 5 == 0 and w.cloud_on:
                    self.pub_cloud.publish(make_cloud(w.cloud_points(), rospy.Time.now()))
                r.sleep()
            except (rospy.ROSException, rospy.ROSInterruptException):
                break                                     # node shutting down

    def track_invariants(self, s):
        w = self.world
        with w.lock:
            rx, ry, ryaw, v = w.x, w.y, w.yaw, w.v
            px, py = w.person
        half = w.W / 2.0
        corners = []
        for sx in (-0.5, 0.5):
            for sy in (-0.5, 0.5):
                cx = rx + sx * w.rob_len * math.cos(ryaw) - sy * w.rob_w * math.sin(ryaw)
                cy = ry + sx * w.rob_len * math.sin(ryaw) + sy * w.rob_w * math.cos(ryaw)
                corners.append((cx, cy))
        wall_gap = min(half - abs(cy) for _, cy in corners)
        front = max(cx for cx, _ in corners)
        d = rect_circle_distance(rx, ry, ryaw, w.rob_len, w.rob_w, px, py, w.p_r)
        st = s["stats"]
        st["min_wall_gap"] = min(st["min_wall_gap"], wall_gap)
        st["min_person_gap"] = min(st["min_person_gap"], d)
        st["max_v"] = max(st["max_v"], v)
        st["max_front_x"] = max(st["max_front_x"], front)
        st["max_abs_y"] = max(st["max_abs_y"], abs(ry))
        if s.get("ended") and abs(v) > 0.02:
            st["moving_after_end"] = max(st["moving_after_end"], abs(v))

    def run_scenario(self, idx, name):
        a = self.args
        spec = dict(SCENARIOS[name])
        w = self.world
        # put the world back: robot on its mark (odom keeps running), person on the start line
        with w.lock:
            w.cmd = (0.0, 0.0)
            w.reset_robot()
            w.person = [float(self.cfg.get_path("corridor.start_x")), 0.0]
            w.person_v = 0.0
            w.person_target_y = 0.0
            w.cloud_on = True
        time.sleep(2.0)                                   # tracker sees the new scene
        tid = "P900_B1_T%02d_%s" % (idx, name)
        s = dict(spec, trial_id=tid, stats=dict(min_wall_gap=9.9, min_person_gap=9.9, max_v=0.0,
                                                 max_front_x=-9.9, max_abs_y=0.0,
                                                 moving_after_end=0.0))
        self.scn = s
        req = {"trial_id": tid, "participant": 900, "block": 1, "trial": idx, "walk_index": idx,
               "type": spec["type"], "message": spec["message"], "side": spec["side"],
               "stimulus_id": "%s_%s" % (spec["message"], spec["side"]), "code": "4719",
               "out_dir": os.path.join(a.out, "SYNTHETIC_P900"), "repeat_of": None,
               "synthetic": True, "overrides": {}}
        self.pub_req.publish(String(data=json.dumps(req)))
        t0 = time.time()
        outcome, end_ev = None, None
        while time.time() - t0 < a.trial_timeout and not rospy.is_shutdown():
            with self.ev_lock:
                for e in self.events:
                    if e.get("trial_id") == tid and e.get("event") == "trial_end":
                        outcome, end_ev = e.get("outcome"), e
            if outcome:
                break
            time.sleep(0.1)
        s["ended"] = True
        time.sleep(2.0)                                   # robot must stay still after the end
        self.scn = None
        with self.ev_lock:
            evs = [e for e in self.events if e.get("trial_id") == tid]
        names = [e.get("event") for e in evs]
        st = s["stats"]
        stop_x = float(self.cfg.get_path("robot.stop_x"))
        problems = []
        if outcome is None:
            problems.append("no trial_end within %.0f s" % a.trial_timeout)
        elif outcome not in spec["expect"]:
            problems.append("outcome %s, expected %s" % (outcome, "/".join(spec["expect"])))
        if st["max_v"] > float(self.cfg.get_path("robot.v_robot_limit")) + 0.02:
            problems.append("speed %.2f above v_robot_limit" % st["max_v"])
        if st["max_front_x"] > stop_x + w.rob_len / 2 + 0.05:
            problems.append("front x %.2f beyond stop_x + half length" % st["max_front_x"])
        if st["min_wall_gap"] < 0.0:
            problems.append("robot touched a wall (gap %.3f)" % st["min_wall_gap"])
        if st["min_person_gap"] <= 0.0:
            problems.append("robot touched the person")
        if st["moving_after_end"] > 0.0:
            problems.append("robot still moving %.2f m/s 2 s after trial_end" % st["moving_after_end"])
        if spec["type"] == "catch" and st["max_v"] > 0.02:
            problems.append("robot moved in a catch trial")
        safety = [e for e in evs if e.get("event") in ("safety_stop", "abort")]
        res = dict(name=name, trial_id=tid, outcome=outcome, ok=not problems, problems=problems,
                   events=names, safety=[(e.get("event"), e.get("reason")) for e in safety],
                   stats={k: round(v, 3) for k, v in st.items()},
                   end=end_ev)
        print("[%s] %-10s outcome=%-12s ok=%s  max_v=%.2f min_wall=%.3f min_person=%.3f "
              "front_x=%.2f |y|max=%.2f %s%s" % (
                  time.strftime("%H:%M:%S"), name, outcome, not problems, st["max_v"],
                  st["min_wall_gap"], st["min_person_gap"], st["max_front_x"], st["max_abs_y"],
                  ("safety=%s " % res["safety"]) if safety else "",
                  ("PROBLEMS: " + "; ".join(problems)) if problems else ""))
        print("           events: " + " ".join(n for n in names if n not in ("person_cross",)))
        sys.stdout.flush()
        return res


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--out", default="/tmp/hthp_bench")
    ap.add_argument("--config", default="")
    ap.add_argument("--scenarios", default=",".join(SCENARIOS))
    ap.add_argument("--lag", type=float, default=0.2, help="drive response time constant (s)")
    ap.add_argument("--trial-timeout", type=float, default=60.0)
    ap.add_argument("--controller-wait", type=float, default=20.0)
    ap.add_argument("--i-know-what-i-am-doing", action="store_true")
    a = ap.parse_args(rospy.myargv()[1:])
    master = os.environ.get("ROS_MASTER_URI", "")
    if master.rstrip("/").endswith(":11311") and not a.i_know_what_i_am_doing:
        sys.exit("refusing: ROS_MASTER_URI %s is the robot's real master. Use a private master "
                 "(tools/robot_bench.sh uses port 11411)." % master)
    os.makedirs(a.out, exist_ok=True)
    rospy.init_node("robot_bench_world")
    b = Bench(a)
    th = threading.Thread(target=b.physics_loop)
    th.daemon = True
    th.start()
    # wait until the controller is subscribed to trial requests
    t0 = time.time()
    while b.pub_req.get_num_connections() == 0 and time.time() - t0 < a.controller_wait:
        time.sleep(0.2)
    if b.pub_req.get_num_connections() == 0:
        sys.exit("pass_controller did not subscribe to /hri/trial_request")
    time.sleep(3.0)
    results = []
    for i, name in enumerate([n for n in a.scenarios.split(",") if n], start=1):
        results.append(b.run_scenario(i, name))
    with open(os.path.join(a.out, "bench_results.json"), "w") as f:
        json.dump(results, f, indent=1, default=str)
    n_ok = sum(1 for r in results if r["ok"])
    print("SUMMARY: %d/%d scenarios ok (details: %s)" % (n_ok, len(results),
                                                       os.path.join(a.out, "bench_results.json")))
    rospy.signal_shutdown("done")
    sys.exit(0 if n_ok == len(results) else 1)


if __name__ == "__main__":
    main()
