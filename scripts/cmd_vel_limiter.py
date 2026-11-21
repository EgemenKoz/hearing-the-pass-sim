#!/usr/bin/env python3
"""Velocity and acceleration limits of the real Moborobo, between your
controller and the simulated drive.

  in   cmd_vel          (geometry_msgs/Twist) what your script publishes
  out  cmd_vel_limited  what the diff-drive plugin follows

Private parameters (set from launch/corridor.launch):
  max_v      forward speed limit, m/s          (default 1.5, real robot)
  max_v_rev  reverse speed limit, m/s          (default 0.5)
  max_w      turn rate limit, rad/s            (default 2.0)
  acc_v      linear acceleration, m/s^2        (default 1.0)
  dec_v      linear deceleration, m/s^2        (default 1.5)
  acc_w      angular acceleration, rad/s^2     (default 3.0)
  timeout    stop when no command for this long, s (default 0.5)
  rate       output rate, Hz                   (default 50)
Only max_v = 1.5 m/s is a known figure of the real robot; the others are
placeholders to set when its specs are known.
"""
import math

import rospy
from geometry_msgs.msg import Twist


def clamp(x, lo, hi):
    return max(lo, min(hi, x))


def main():
    rospy.init_node("cmd_vel_limiter")
    p = {k: float(rospy.get_param("~" + k, d)) for k, d in (
        ("max_v", 1.5), ("max_v_rev", 0.5), ("max_w", 2.0), ("acc_v", 1.0),
        ("dec_v", 1.5), ("acc_w", 3.0), ("timeout", 0.5), ("rate", 50.0))}
    pub = rospy.Publisher("cmd_vel_limited", Twist, queue_size=1)
    target = [0.0, 0.0]
    last = [rospy.Time(0)]

    def on_cmd(m):
        target[0] = clamp(m.linear.x, -p["max_v_rev"], p["max_v"])
        target[1] = clamp(m.angular.z, -p["max_w"], p["max_w"])
        last[0] = rospy.Time.now()

    rospy.Subscriber("cmd_vel", Twist, on_cmd, queue_size=1)
    rospy.loginfo("cmd_vel_limiter: %s", ", ".join("%s=%g" % kv for kv in p.items()))
    v = w = 0.0
    dt = 1.0 / p["rate"]
    r = rospy.Rate(p["rate"])
    while not rospy.is_shutdown():
        tv, tw = target
        if (rospy.Time.now() - last[0]).to_sec() > p["timeout"]:
            tv = tw = 0.0
        # speeding up away from zero uses acc_v, slowing towards zero dec_v
        a = p["acc_v"] if abs(tv) > abs(v) and tv * v >= 0 else p["dec_v"]
        v += clamp(tv - v, -a * dt, a * dt)
        w += clamp(tw - w, -p["acc_w"] * dt, p["acc_w"] * dt)
        out = Twist()
        out.linear.x = 0.0 if math.isclose(v, 0.0, abs_tol=1e-6) else v
        out.angular.z = 0.0 if math.isclose(w, 0.0, abs_tol=1e-6) else w
        pub.publish(out)
        try:
            r.sleep()
        except rospy.ROSTimeMovedBackwardsException:
            # /gazebo/reset_simulation: start again from rest
            v = w = 0.0
            target[0] = target[1] = 0.0
            last[0] = rospy.Time(0)
            r = rospy.Rate(p["rate"])
        except rospy.ROSInterruptException:
            break


if __name__ == "__main__":
    main()
