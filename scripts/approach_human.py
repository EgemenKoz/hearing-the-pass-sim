#!/usr/bin/env python3
"""Example test: drive up behind the person along the corridor and stop at a
given distance.  A starting point for your own scripts, not a social
navigation method.

Uses ground truth (/gazebo/model_states) for the robot.  The person's position
comes from its scripted trajectory in /corridor (written by make_corridor.py,
loaded by the launch file) and the sim clock, exactly as the actor moves; the
actor's own reported pose is logged next to it (hx_actor) as a check.
Publishes cmd_vel (through the 1.5 m/s limiter when it is on) and logs one
row per control step to a CSV.

  rosrun moborobo_hri approach_human.py --speed 1.2 --stop-dist 1.0
  scripts/approach_human.py --speed 1.5 --stop-dist 1.5 --log /tmp/run1.csv
  scripts/approach_human.py --no-reset     # start from wherever the robot is
"""
import argparse
import csv
import math
import os
import time

import rospy
from gazebo_msgs.msg import ModelStates
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class HumanTrack:
    """Person's position from the scripted path (see human_body_follower.py)."""

    def __init__(self):
        h = rospy.get_param("/corridor/human", {})
        self.mode = h.get("mode", "none")
        self.x0, self.y = float(h.get("x", 0.0)), float(h.get("y", 0.0))
        self.speed, self.delay = float(h.get("speed", 0.0)), float(h.get("delay", 0.0))
        self.end_x = float(h.get("end_x", self.x0))
        self.measured = None

    def scripted(self, t):
        if self.mode != "walking" or t <= self.delay:
            return self.x0, self.y
        return min(self.x0 + self.speed * (t - self.delay), self.end_x), self.y

    def pose(self, t):
        return self.scripted(t)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--speed", type=float, default=1.0, help="cruise speed, m/s (limiter caps at 1.5)")
    ap.add_argument("--stop-dist", type=float, default=1.0,
                    help="centre-to-centre distance to keep behind the person, m")
    ap.add_argument("--lane-y", type=float, default=None,
                    help="y to drive along (default: the person's y)")
    ap.add_argument("--k-dist", type=float, default=0.8, help="speed per metre of distance error")
    ap.add_argument("--timeout", type=float, default=60.0, help="give up after this many sim seconds")
    ap.add_argument("--log", default=None, help="CSV file (default logs/approach_<time>.csv)")
    ap.add_argument("--robot-model", default="moborobo")
    ap.add_argument("--no-reset", action="store_true",
                    help="do not reset the simulation first.  By default the script calls "
                         "/gazebo/reset_simulation, which puts the robot back at its spawn "
                         "pose and restarts the person's walk at sim time 0, so every run "
                         "starts the same way")
    a = ap.parse_args(rospy.myargv()[1:])

    rospy.init_node("approach_human")
    human = HumanTrack()
    state = {"robot": None, "v_odom": 0.0}

    def on_states(m):
        for name, pose in zip(m.name, m.pose):
            if name == a.robot_model:
                state["robot"] = (pose.position.x, pose.position.y, yaw_of(pose.orientation))
            elif name == "human":
                human.measured = (pose.position.x, pose.position.y)

    def on_odom(m):
        state["v_odom"] = m.twist.twist.linear.x

    rospy.Subscriber("/gazebo/model_states", ModelStates, on_states, queue_size=1)
    rospy.Subscriber("odom", Odometry, on_odom, queue_size=1)
    pub = rospy.Publisher("cmd_vel", Twist, queue_size=1)

    log = a.log or os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "logs",
                                time.strftime("approach_%Y%m%d_%H%M%S.csv"))
    os.makedirs(os.path.dirname(os.path.abspath(log)), exist_ok=True)
    f = open(log, "w", newline="")
    w = csv.writer(f)
    w.writerow(("t", "x", "y", "yaw", "v_cmd", "w_cmd", "v_odom", "hx", "hy", "dist", "gap_along",
                "hx_actor"))

    if not a.no_reset:
        from std_srvs.srv import Empty
        pub.publish(Twist())
        rospy.wait_for_service("/gazebo/reset_simulation", timeout=30)
        rospy.ServiceProxy("/gazebo/reset_simulation", Empty)()
        state["robot"] = None
        human.measured = None
        time.sleep(0.5)          # wall time: sim time just jumped back
    t_wait = time.time()
    while not rospy.is_shutdown() and state["robot"] is None:
        if time.time() - t_wait > 30:
            rospy.logerr("no pose of model '%s' in /gazebo/model_states", a.robot_model)
            return
        rospy.sleep(0.1)
    rate = rospy.Rate(20)
    t0 = rospy.get_time()
    settled = 0.0
    rospy.loginfo("approach: speed %.2f m/s, stop at %.2f m, log %s", a.speed, a.stop_dist, log)
    while not rospy.is_shutdown():
        t = rospy.get_time() - t0
        x, y, th = state["robot"]
        hx, hy = human.pose(rospy.get_time())
        dist = math.hypot(hx - x, hy - y)
        gap = hx - x                                    # along the corridor
        lane = hy if a.lane_y is None else a.lane_y

        v = max(0.0, min(a.speed, a.k_dist * (gap - a.stop_dist)))
        if gap < a.stop_dist:
            v = 0.0
        w_cmd = max(-1.5, min(1.5, 1.2 * (lane - y) - 2.0 * math.atan2(math.sin(th), math.cos(th))))
        cmd = Twist()
        cmd.linear.x, cmd.angular.z = v, w_cmd
        pub.publish(cmd)
        w.writerow(("%.3f" % t, "%.4f" % x, "%.4f" % y, "%.4f" % th, "%.3f" % v, "%.3f" % w_cmd,
                    "%.3f" % state["v_odom"], "%.4f" % hx, "%.4f" % hy, "%.4f" % dist, "%.4f" % gap,
                    "%.4f" % human.measured[0] if human.measured is not None else ""))

        settled = settled + 0.05 if (v == 0.0 and abs(state["v_odom"]) < 0.02) else 0.0
        if settled > 2.0 and (human.mode != "walking" or hx >= human.end_x - 1e-3):
            rospy.loginfo("stopped %.2f m behind the person (centre to centre %.2f m) at t=%.1f s",
                          gap, dist, t)
            break
        if t > a.timeout:
            rospy.logwarn("timeout after %.0f s, gap %.2f m", t, gap)
            break
        rate.sleep()
    pub.publish(Twist())
    f.close()


if __name__ == "__main__":
    main()
