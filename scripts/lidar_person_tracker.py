#!/usr/bin/env python3
"""Person position and wall pose from the robot's LiDAR (RS-LiDAR-16 on the real robot).

Thin rospy wrapper around ``hearing_pass.lidar.PersonTracker`` (all logic is ROS-free and
unit-tested in tests/test_lidar.py). Contract: docs/INTERFACES.md section 3.

Subscribes
    tracking.cloud_topic  sensor_msgs/PointCloud2 (real robot: /rslidar_points), or
    tracking.scan_topic   sensor_msgs/LaserScan when that is non-empty (sim: /scan)
    /hri/state            std_msgs/String JSON from the pass controller: robot [x, y, yaw, v] in
                          the corridor frame (used for the corridor x bounds and the acquisition
                          window while a trial runs, i.e. state != IDLE; optional). While the
                          controller is IDLE (or silent) the track is dropped before every scan,
                          so the person estimate between trials is always a fresh acquisition
                          (the nearest person-sized cluster ahead): the controller's
                          start-placement check then measures the participant on the start line,
                          not an object the track was locked on during the previous walk
    /hri/events           std_msgs/String JSON: the track is reset at every ``trial_start`` so
                          every trial acquires the participant the same way
Publishes
    /person_pose          geometry_msgs/PointStamped, frame ``base_link`` (robot centre), stamp =
                          the cloud's stamp; only when a person cluster was measured in this scan
    /hri/wall_pose        std_msgs/String JSON {"stamp": scan time, "y": robot lateral position
                          (m), "yaw": robot yaw (rad), "quality": 0..1, "width": m} in the
                          corridor frame (hearing_pass.io_formats.wall_pose_json); the stamp lets
                          the controller apply the correction against its pose at the scan time;
                          only when the fit quality >= wall_q_min (and tracking.wall_fit is true)
Prints one diagnostic line per second.

Usage (inside the robot container, after ``source scripts/robot_session.sh``-style setup)::

    rosrun moborobo_hri lidar_person_tracker.py                       # config defaults
    rosrun moborobo_hri lidar_person_tracker.py _config:=/path/experiment.yaml
    rosrun moborobo_hri lidar_person_tracker.py _scan_topic:=/scan _lidar_z:=0.62   # sim, 2-D
    rosrun moborobo_hri lidar_person_tracker.py _set:="tracking.cluster_tol=0.2 tracking.lidar_yaw=0.02"

Private params (all optional): ``~config`` (path), ``~set`` (space-separated config overrides
``section.key=value``), ``~cloud_topic``, ``~scan_topic``, ``~rate``, ``~frame_id``
(default base_link), ``~state_topic`` (/hri/state), ``~events_topic`` (/hri/events),
``~lidar_x/_y/_z/_yaw/_pitch/_roll`` (mounting, override tracking.lidar_*), and any
``TrackerParams`` setting (e.g. ``~gate_radius``, ``~centre_method``, ``~centre_offset``,
``~near_percentile``, ``~acquire_max_range``, ``~wall_q_min``; see src/hearing_pass/lidar.py).

``/person_pose`` is the person's body *centre* (default ``centre_method`` ``surface``: near
surface of the cluster along the sensor ray + ``person.radius``), because the pass controller
treats it as the centre of a circle of ``person.radius``. The raw cluster centroid (biased
~0.2 m towards the robot) is only shown in the 1 Hz line, for the dry-run calibration.
"""
import json
import math
import os
import sys
import threading
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "src"))

import rospy  # noqa: E402
from geometry_msgs.msg import PointStamped  # noqa: E402
from sensor_msgs.msg import LaserScan, PointCloud2  # noqa: E402
from std_msgs.msg import String  # noqa: E402

from hearing_pass.config import load_config, parse_set_args  # noqa: E402
from hearing_pass.io_formats import wall_pose_json  # noqa: E402
from hearing_pass.lidar import (LidarMount, PersonTracker, TrackerParams,  # noqa: E402
                                cloud_to_xyz, field_layout, scan_to_xyz)


IDLE_STATES = ("IDLE",)


def _param(name, default):
    return rospy.get_param("~" + name, default)


class TrackerNode(object):
    def __init__(self):
        cfg_path = _param("config", "") or None
        sets = str(_param("set", "")).split()
        self.cfg = load_config(cfg_path, overrides=parse_set_args(sets))
        cfg = self.cfg
        mount = LidarMount(
            _param("lidar_x", cfg.get_path("tracking.lidar_x")),
            _param("lidar_y", cfg.get_path("tracking.lidar_y")),
            _param("lidar_z", cfg.get_path("tracking.lidar_z")),
            _param("lidar_yaw", cfg.get_path("tracking.lidar_yaw")),
            _param("lidar_pitch", cfg.get_path("tracking.lidar_pitch", 0.0)),
            _param("lidar_roll", cfg.get_path("tracking.lidar_roll", 0.0)))
        overrides = {"mount": mount}
        for key in TrackerParams.DEFAULTS:
            if rospy.has_param("~" + key):
                overrides[key] = rospy.get_param("~" + key)
        for key in ("z_min", "z_max", "cluster_tol", "min_points", "max_cluster_width",
                    "wall_exclusion", "wall_fit"):
            if rospy.has_param("~" + key):
                overrides[key] = rospy.get_param("~" + key)
        self.params = TrackerParams.from_config(cfg, **overrides)
        self.tracker = PersonTracker(self.params)
        self.rate = float(_param("rate", cfg.get_path("tracking.rate")))
        self.frame_id = str(_param("frame_id", "base_link"))
        self.cloud_topic = str(_param("cloud_topic", cfg.get_path("tracking.cloud_topic")))
        self.scan_topic = str(_param("scan_topic", cfg.get_path("tracking.scan_topic")) or "")
        self.lock = threading.Lock()
        self.robot_pose = None          # (x, y, yaw), wall time received
        self.idle = True                # controller IDLE / not running: re-acquire every scan
        self.last_proc_stamp = None
        self.stats = {"scans": 0, "proc": 0, "person": 0, "wall": 0, "ms": 0.0}
        self.last_res = None
        self.last_print = time.time()

        self.pub_person = rospy.Publisher("/person_pose", PointStamped, queue_size=5)
        self.pub_wall = rospy.Publisher("/hri/wall_pose", String, queue_size=5)
        rospy.Subscriber(str(_param("state_topic", "/hri/state")), String, self.on_state,
                         queue_size=5)
        rospy.Subscriber(str(_param("events_topic", "/hri/events")), String, self.on_event,
                         queue_size=50)
        if self.scan_topic:
            self.source = self.scan_topic
            rospy.Subscriber(self.scan_topic, LaserScan, self.on_scan, queue_size=1,
                             buff_size=2 ** 22)
        else:
            self.source = self.cloud_topic
            rospy.Subscriber(self.cloud_topic, PointCloud2, self.on_cloud, queue_size=1,
                             buff_size=2 ** 24)
        rospy.loginfo("[tracker] source %s, rate %.1f Hz, %r", self.source, self.rate, mount)
        rospy.loginfo("[tracker] params %s", json.dumps(self.params.as_dict(), sort_keys=True))
        rospy.Timer(rospy.Duration(1.0), self.print_diag)

    # ------------------------------------------------------------------ inputs
    def on_state(self, msg):
        try:
            st = json.loads(msg.data)
            r = st.get("robot")
            with self.lock:
                self.idle = st.get("state") in IDLE_STATES
            if (st.get("state") in IDLE_STATES or r is None or len(r) < 3
                    or any(v is None for v in r[:3])):
                # between trials the odometry pose is not reset yet (robot driven back by
                # joystick): do not use it for bounds / acquisition
                with self.lock:
                    self.robot_pose = None
                return
            with self.lock:
                self.robot_pose = ((float(r[0]), float(r[1]), float(r[2])), time.time())
        except (ValueError, TypeError, AttributeError):
            pass

    def on_event(self, msg):
        try:
            ev = json.loads(msg.data)
        except ValueError:
            return
        if ev.get("event") == "trial_start":
            with self.lock:
                self.tracker.reset_track()
            rospy.loginfo("[tracker] trial_start %s: track reset", ev.get("trial_id"))

    def _due(self, stamp):
        if self.rate <= 0 or self.last_proc_stamp is None:
            return True
        return stamp - self.last_proc_stamp >= 0.9 / self.rate

    def on_cloud(self, msg):
        self.stats["scans"] += 1
        stamp = msg.header.stamp.to_sec()
        if not self._due(stamp):
            return
        lay = field_layout(msg.fields)
        try:
            offs = (lay["x"][0], lay["y"][0], lay["z"][0])
            dts = (lay["x"][1], lay["y"][1], lay["z"][1])
        except KeyError:
            rospy.logerr_throttle(5.0, "[tracker] cloud has no x/y/z fields: %s" % sorted(lay))
            return
        xyz = cloud_to_xyz(msg.data, msg.point_step, msg.width, msg.height, msg.row_step,
                           offsets=offs, datatypes=dts, is_bigendian=msg.is_bigendian)
        self.handle(xyz, msg.header)

    def on_scan(self, msg):
        self.stats["scans"] += 1
        stamp = msg.header.stamp.to_sec()
        if not self._due(stamp):
            return
        xyz = scan_to_xyz(msg.ranges, msg.angle_min, msg.angle_increment, msg.range_min,
                          msg.range_max)
        self.handle(xyz, msg.header)

    # ------------------------------------------------------------------ processing
    def handle(self, xyz, header):
        stamp = header.stamp.to_sec()
        t0 = time.time()
        with self.lock:
            pose, age = None, None
            if self.robot_pose is not None:
                pose, t_rx = self.robot_pose
                age = time.time() - t_rx
            res = self.tracker.process(xyz, stamp, robot_pose=pose, robot_pose_age=age,
                                       reacquire=self.idle)
        self.last_proc_stamp = stamp
        self.stats["proc"] += 1
        self.stats["ms"] += (time.time() - t0) * 1000.0
        self.last_res = res
        if res["person"] is not None:
            m = PointStamped()
            m.header.stamp = header.stamp
            m.header.frame_id = self.frame_id
            m.point.x, m.point.y, m.point.z = res["person"][0], res["person"][1], 0.0
            self.pub_person.publish(m)
            self.stats["person"] += 1
        w = res["wall"]
        if w is not None and w.ok and w.quality >= self.params.wall_q_min:
            self.pub_wall.publish(String(data=wall_pose_json(stamp, w.y, w.yaw, w.quality,
                                                             w.width)))
            self.stats["wall"] += 1

    def print_diag(self, _evt):
        now = time.time()
        dt = max(now - self.last_print, 1e-6)
        self.last_print = now
        s, self.stats = self.stats, {"scans": 0, "proc": 0, "person": 0, "wall": 0, "ms": 0.0}
        r = self.last_res
        if r is None:
            line = "no scans on %s yet" % self.source
        else:
            if r["person"] is not None:
                info = r["person_info"]
                pers = "person (%+.2f, %+.2f) [%s; raw centroid (%+.2f, %+.2f)] n=%d "                        "size=%.2f %s" % (r["person"][0], r["person"][1],
                                         info.get("centre_method", "?"), info["x"], info["y"],
                                         info["n"], info["size"], info["how"])
            else:
                pers = "person --"
            w = r["wall"]
            if w is not None and w.ok:
                wall = "wall y=%+.3f yaw=%+.1fdeg q=%.2f W=%s" % (
                    w.y, math.degrees(w.yaw), w.quality,
                    "-" if w.width is None else "%.2f" % w.width)
            else:
                wall = "wall --"
            line = "%s | %s | bounds=%s pts=%d band=%d kept=%d cl=%d cand=%d" % (
                pers, wall, r["bounds"], r["n_in"], r["n_band"], r["n_kept"],
                r["n_clusters"], r["n_candidates"])
        rospy.loginfo("[tracker] %.1f Hz in, %.1f Hz proc (%.1f ms), person %.1f Hz, wall %.1f Hz"
                      " | %s", s["scans"] / dt, s["proc"] / dt,
                      s["ms"] / max(s["proc"], 1), s["person"] / dt, s["wall"] / dt, line)


def main():
    rospy.init_node("lidar_person_tracker")
    TrackerNode()
    rospy.spin()


if __name__ == "__main__":
    main()
