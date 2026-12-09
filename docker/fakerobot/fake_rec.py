#!/usr/bin/env python3
"""Recorder for the fake-robot rehearsal (SYNTHETIC): writes what the real-robot nodes publish
next to the simulated truth, with the receive time, for analyze.py.

    fake_rec.py OUT_DIR

Files in OUT_DIR (all SYNTHETIC_ prefixed, CSV with a header):
    SYNTHETIC_truth.csv        /fake/truth        t, robot x y yaw v w, person x y vx vy, odom x y yaw, flags
    SYNTHETIC_person_pose.csv  /person_pose       t_rx, stamp, frame, x, y
    SYNTHETIC_wall_pose.csv    /hri/wall_pose     t_rx, stamp, y, yaw, quality, width
    SYNTHETIC_state.csv        /hri/state         t_rx, state, trial_id, robot x y yaw v, person x y age
    SYNTHETIC_cmd_vel.csv      /cmd_vel           t_rx, v, w
    SYNTHETIC_odom.csv         /odom              t_rx, stamp, x, y, yaw, v
    SYNTHETIC_cloud.csv        /rslidar_points    t_rx, stamp, frame, width, height, point_step
    SYNTHETIC_events.jsonl     /hri/events        {"t_rx": ..., "ev": {...}}
"""
import json
import math
import os
import sys
import threading

import rospy
from geometry_msgs.msg import PointStamped, Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import String

out_dir = sys.argv[1]
os.makedirs(out_dir, exist_ok=True)
lock = threading.Lock()
files = {}


def w(name, header, row):
    with lock:
        f = files.get(name)
        if f is None:
            f = files[name] = open(os.path.join(out_dir, "SYNTHETIC_" + name), "a", buffering=1)
            if header and f.tell() == 0:
                f.write(header + "\n")
        f.write(row + "\n")


def fmt(*v):
    return ",".join("" if x is None else ("%.6f" % x if isinstance(x, float) else str(x))
                    for x in v)


def on_truth(m):
    d = json.loads(m.data)
    r, p, o = d["robot"], d["person"], d["odom"]
    w("truth.csv", "t,rx,ry,ryaw,v,w,px,py,pvx,pvy,ox,oy,oyaw,cloud_on,odom_on,person_visible,"
      "trial_id,wd_trips",
      fmt(d["t"], r[0], r[1], r[2], r[3], r[4], p[0], p[1], p[2], p[3], o[0], o[1], o[2],
          int(d["cloud_on"]), int(d["odom_on"]), int(d["person_visible"]), d["trial_id"] or "",
          d["wd_trips"]))


def on_person(m):
    w("person_pose.csv", "t_rx,stamp,frame,x,y",
      fmt(rospy.get_time(), m.header.stamp.to_sec(), m.header.frame_id, m.point.x, m.point.y))


def on_wall(m):
    try:
        d = json.loads(m.data)
    except ValueError:
        return
    w("wall_pose.csv", "t_rx,stamp,y,yaw,quality,width",
      fmt(rospy.get_time(), float(d.get("stamp")), float(d.get("y")), float(d.get("yaw")),
          float(d.get("quality")), d.get("width")))


def on_state(m):
    try:
        d = json.loads(m.data)
    except ValueError:
        return
    r = (d.get("robot") or [None] * 4) + [None] * 4
    p = (d.get("person") or [None] * 3) + [None] * 3

    def f(v):
        return None if v is None else float(v)
    w("state.csv", "t_rx,state,trial_id,rx,ry,ryaw,rv,px,py,page",
      fmt(rospy.get_time(), d.get("state"), d.get("trial_id") or "", f(r[0]), f(r[1]), f(r[2]),
          f(r[3]), f(p[0]), f(p[1]), f(p[2])))


def on_cmd(m):
    w("cmd_vel.csv", "t_rx,v,w", fmt(rospy.get_time(), m.linear.x, m.angular.z))


def on_odom(m):
    q = m.pose.pose.orientation
    yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
    w("odom.csv", "t_rx,stamp,x,y,yaw,v",
      fmt(rospy.get_time(), m.header.stamp.to_sec(), m.pose.pose.position.x,
          m.pose.pose.position.y, yaw, m.twist.twist.linear.x))


def on_cloud(m):
    w("cloud.csv", "t_rx,stamp,frame,width,height,point_step",
      fmt(rospy.get_time(), m.header.stamp.to_sec(), m.header.frame_id, m.width, m.height,
          m.point_step))


def on_event(m):
    try:
        d = json.loads(m.data)
    except ValueError:
        d = {"raw": m.data}
    w("events.jsonl", None, json.dumps({"t_rx": rospy.get_time(), "ev": d}, sort_keys=True))


rospy.init_node("fake_rec")
rospy.Subscriber("/fake/truth", String, on_truth, queue_size=500)
rospy.Subscriber("/person_pose", PointStamped, on_person, queue_size=100)
rospy.Subscriber("/hri/wall_pose", String, on_wall, queue_size=100)
rospy.Subscriber("/hri/state", String, on_state, queue_size=100)
rospy.Subscriber("/cmd_vel", Twist, on_cmd, queue_size=200)
rospy.Subscriber("/odom", Odometry, on_odom, queue_size=200)
rospy.Subscriber(rospy.get_param("~cloud_topic", "/rslidar_points"), PointCloud2, on_cloud,
                 queue_size=5, buff_size=2 ** 24)
rospy.Subscriber("/hri/events", String, on_event, queue_size=500)
rospy.spin()
with lock:
    for f in files.values():
        f.close()
