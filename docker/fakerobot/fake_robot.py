#!/usr/bin/env python3
"""SYNTHETIC fake MOBOROBO for rehearsing launch/experiment_robot.launch (no motors, no LiDAR).

One rospy node that stands in for everything experiment_robot.launch expects from the robot
(docs/INTERFACES.md par. 3 and 5) plus the walking participant:

    subscribes  /cmd_vel (geometry_msgs/Twist)      <- pass_controller (real: kinematics_node)
                /hri/events, /hri/trial_request      (to move the SIM-ONLY person per trial)
    publishes   /odom (nav_msgs/Odometry, odom -> base_link, ~27 Hz, never reset)
                /rslidar_points (sensor_msgs/PointCloud2, frame rslidar, 10 Hz, organised
                    16 x 1800, NaN = no return, stamp = end of the revolution)
                /joy (sensor_msgs/Joy, F710 layout: 11 buttons, 8 axes; latched idle message)
                /fake/truth (std_msgs/String JSON, 50 Hz): the simulated truth for fake_rec.py

EVERYTHING here is a MODEL ESTIMATE (fake_core.py). Not study data.

Private params
    ~config, ~set            same config / overrides as the launch (person_sim.* are used here)
    ~body                    cylinder | human                     [cylinder]
    ~lag_s, ~tau_s           drive delay / first-order lag         [robot.actuation_lag_s, 0.05]
    ~v_max                   kinematics_node speed cap (m/s)       [0.80]
    ~odom_rate, ~cloud_rate  [27.0, 10.0]
    ~cloud_topic, ~cloud_frame, ~cloud_layout (xyzi16|pcl32|xyzirt26)  [/rslidar_points, rslidar, xyzi16]
    ~cloud_stamp_offset_s    added to the cloud stamp (LiDAR clock not the host clock)  [0]
    ~cloud_delay_s           driver / transport delay before publishing  [0.005]
    ~noise_sd                range noise (m)                        [0.02]
    ~seam_az_deg             direction where the revolution starts / ends (0 = ahead)  [0]
    ~mount_err_x, ~mount_err_yaw_deg   TRUE mount = tracking.lidar_* + this (unmeasured mount)
    ~place_dx, ~place_dy, ~place_dyaw_deg   robot placement error at every trial start
    ~odom_yaw_scale, ~odom_lin_scale   odometry scale errors        [1.0, 1.0]
    ~extras                  JSON [[x, y, r, z0, z1], ...] static cylinders (bystander, tripod)
    ~end_walls               closed corridor ends                   [false]
    ~start_delay_s           person starts walking this long after trial_start  [1.0]
    ~reset_delay_s           robot + person back on their marks this long after trial_end [1.5]
    ~faults                  JSON list, one fault per walk_index, e.g.
        [{"walk": 2, "what": "person_stop", "x": 2.6},
         {"walk": 3, "what": "step_in", "x": 2.8},
         {"walk": 4, "what": "cloud_stop", "robot_x": 0.0, "dur": 99},
         {"walk": 5, "what": "odom_stop", "robot_x": 0.0, "dur": 99},
         {"walk": 6, "what": "joy_l1", "robot_x": 0.0, "dur": 2.0},
         {"walk": 7, "what": "right_wheel_stall", "robot_x": 0.0, "dur": 1.0},
         {"walk": 8, "what": "person_vanish", "robot_x": 0.0, "dur": 99},
         {"walk": 9, "what": "kill", "robot_x": 0.0, "pattern": "scripts/pass_controller.py"}]
    (robot_x faults start when the TRUE robot x passes that value while it moves)
"""
import json
import math
import os
import subprocess
import sys
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, "..", ".."))
sys.path.insert(0, os.path.join(REPO, "src"))
sys.path.insert(0, HERE)

import rospy  # noqa: E402
from geometry_msgs.msg import Twist  # noqa: E402
from nav_msgs.msg import Odometry  # noqa: E402
from sensor_msgs.msg import Joy, PointCloud2, PointField  # noqa: E402
from std_msgs.msg import String  # noqa: E402

import fake_core as fc  # noqa: E402
from hearing_pass import conventions as conv  # noqa: E402
from hearing_pass import person_sim as ps  # noqa: E402
from hearing_pass.config import get, load_config, parse_set_args  # noqa: E402


def P(name, default):
    return rospy.get_param("~" + name, default)


def JP(name):
    """List param given as a YAML list (rosparam load) or as a JSON string."""
    v = rospy.get_param("~" + name, None)
    if v in (None, ""):
        return []
    return json.loads(v) if isinstance(v, str) else list(v)


class FakeRobot(object):
    def __init__(self):
        sets = str(P("set", "")).split()
        self.cfg = load_config(P("config", "") or None, overrides=parse_set_args(sets))
        cfg = self.cfg
        self.drive = fc.DriveModel(
            lag_s=float(P("lag_s", get(cfg, "robot.actuation_lag_s", 0.2))),
            tau_s=float(P("tau_s", 0.05)), v_max=float(P("v_max", 0.80)),
            track=float(P("track", 0.40)), watchdog_s=float(P("watchdog_s", 1.0)))
        extras = JP("extras")
        self.world = fc.World(
            cfg, self.drive, body=str(P("body", "cylinder")),
            placement=(float(P("place_dx", 0.0)), float(P("place_dy", 0.0)),
                       math.radians(float(P("place_dyaw_deg", 0.0)))),
            odom_lin_scale=float(P("odom_lin_scale", 1.0)),
            odom_yaw_scale=float(P("odom_yaw_scale", 1.0)), extras=extras,
            end_walls=bool(P("end_walls", False)))
        self.lidar = fc.Rs16Model(noise_sd=float(P("noise_sd", 0.02)),
                                  period_s=1.0 / float(P("cloud_rate", 10.0)),
                                  seam_az_deg=float(P("seam_az_deg", 0.0)))
        self.mount = (float(get(cfg, "tracking.lidar_x")) + float(P("mount_err_x", 0.0)),
                      float(get(cfg, "tracking.lidar_y")),
                      float(get(cfg, "tracking.lidar_z")),
                      float(get(cfg, "tracking.lidar_yaw"))
                      + math.radians(float(P("mount_err_yaw_deg", 0.0))))
        self.odom_period = 1.0 / float(P("odom_rate", 27.0))
        self.cloud_frame = str(P("cloud_frame", "rslidar"))
        self.cloud_layout = str(P("cloud_layout", "xyzi16"))
        self.cloud_stamp_offset = float(P("cloud_stamp_offset_s", 0.0))
        self.cloud_delay = float(P("cloud_delay_s", 0.005))
        self.start_delay = float(P("start_delay_s", 1.0))
        self.reset_delay = float(P("reset_delay_s", 1.5))
        self.faults = dict((int(f["walk"]), f) for f in JP("faults"))
        self.lock = threading.Lock()
        self.requests = {}
        self.trial_id = None
        self.walk = None
        self.trial_active = False
        self.fault = None
        self.fault_t0 = None
        self.cloud_on = True
        self.odom_on = True
        self.joy_pressed = False
        self.t_reset = None
        self.person_idle()

        self.pub_odom = rospy.Publisher("/odom", Odometry, queue_size=20)
        self.pub_cloud = rospy.Publisher(str(P("cloud_topic", "/rslidar_points")), PointCloud2,
                                         queue_size=2)
        self.pub_joy = rospy.Publisher("/joy", Joy, queue_size=5, latch=True)
        self.pub_truth = rospy.Publisher("/fake/truth", String, queue_size=50)
        # joy_to_vel_node on the robot publishes /cmd_vel only while L1 is held
        self.pub_joycmd = rospy.Publisher("/cmd_vel", Twist, queue_size=1)
        rospy.Subscriber("/cmd_vel", Twist, self.on_cmd, queue_size=20)
        rospy.Subscriber("/hri/events", String, self.on_event, queue_size=200)
        rospy.Subscriber("/hri/trial_request", String, self.on_request, queue_size=10)
        self.send_joy(False)
        rospy.logwarn("fake_robot: %s", fc.SYNTHETIC_NOTE)
        rospy.loginfo("fake_robot: body %s, drive lag %.2f s tau %.2f s v_max %.2f, mount %s, "
                      "placement %s, faults %s", self.world.body, self.drive.lag_s,
                      self.drive.tau_s, self.drive.v_max, self.mount, self.world.placement,
                      sorted(self.faults))

    # ------------------------------------------------------------------ person
    def person_params(self, extra=None):
        ov = {"start_delay_s": self.start_delay}
        ov.update(extra or {})
        return ps.person_params(self.cfg, ov, ignore_unknown=True)

    def person_idle(self):
        self.world.set_person(ps.PersonSim(self.person_params(), 0, trial_type="idle"))

    # ------------------------------------------------------------------ callbacks
    def on_cmd(self, msg):
        with self.lock:
            self.drive.command(rospy.get_time(), msg.linear.x, msg.angular.z)

    def on_request(self, msg):
        try:
            req = json.loads(msg.data)
        except ValueError:
            return
        if isinstance(req, dict) and req.get("trial_id"):
            with self.lock:
                self.requests[str(req["trial_id"])] = req

    def on_event(self, msg):
        try:
            ev = json.loads(msg.data)
        except ValueError:
            return
        if not isinstance(ev, dict):
            return
        name, tid = ev.get("event"), ev.get("trial_id")
        t = float(ev.get("t", rospy.get_time()))
        with self.lock:
            if name == "trial_start":
                req = self.requests.get(str(tid), {})
                self.trial_id = tid
                self.walk = req.get("walk_index")
                self.trial_active = True
                self.t_reset = None
                self.fault = self.faults.get(int(self.walk)) if self.walk is not None else None
                self.fault_t0 = None
                extra = {}
                if self.fault is not None:
                    w = self.fault.get("what")
                    if w == "person_stop":
                        extra["end_x"] = float(self.fault["x"])
                    elif w == "step_in":
                        extra["mode"] = "step_into_path"
                        extra["step_at_x"] = float(self.fault["x"])
                        extra["step_speed_factor"] = float(self.fault.get("speed_factor", 1.0))
                    rospy.logwarn("fake_robot: walk %s FAULT %s", self.walk,
                                  json.dumps(self.fault))
                p = self.person_params(extra)
                sim = ps.PersonSim(p, ps.trial_seed(str(tid)), message=ev.get("message"),
                                   side=ev.get("side"), trial_type=ev.get("type", "robot"),
                                   trial_id=str(tid))
                sim.start_walking(t + p["start_delay_s"])
                self.world.set_person(sim)
                rospy.loginfo("fake_robot: trial %s walk %s: person v_h %.3f, walking at +%.1f s",
                              tid, self.walk, sim.v_h, p["start_delay_s"])
            elif name == "message_onset" and tid == self.trial_id:
                sim = self.world.person_sim
                try:
                    code, side = conv.parse_stimulus_id(ev.get("stimulus_id"))
                    r = sim.on_message_onset(t, code, side)
                    rospy.loginfo("fake_robot: person response %s", json.dumps(r))
                except Exception as exc:  # noqa: BLE001
                    rospy.logerr("fake_robot: person cannot react: %s", exc)
            elif name == "trial_end" and tid == self.trial_id:
                self.trial_active = False
                self.t_reset = rospy.get_time() + self.reset_delay

    # ------------------------------------------------------------------ faults
    def send_joy(self, l1):
        m = Joy()
        m.header.stamp = rospy.Time.now()
        m.axes = [0.0] * 8
        m.buttons = [0] * 11
        if l1:
            m.buttons[4] = 1
        self.pub_joy.publish(m)
        self.joy_pressed = bool(l1)

    def run_fault(self, now):
        f = self.fault
        if f is None or not self.trial_active:
            return
        what = f.get("what")
        if what in ("person_stop", "step_in"):
            return
        if self.fault_t0 is None:
            if self.world.robot[0] >= float(f.get("robot_x", -1.0)) and self.world.v > 0.05:
                self.fault_t0 = now
                rospy.logwarn("fake_robot: FAULT %s starts at t=%.3f robot_x=%.3f v=%.2f", what,
                              now, self.world.robot[0], self.world.v)
                if what == "cloud_stop":
                    self.cloud_on = False
                elif what == "odom_stop":
                    self.odom_on = False
                elif what == "joy_l1":
                    self.send_joy(True)
                elif what == "right_wheel_stall":
                    self.drive.right_stall_until = now + float(f.get("dur", 1.0))
                elif what == "person_vanish":
                    self.world.person_visible = False
                elif what == "kill":
                    # a node dies mid-pass (SIGKILL: no shutdown hook, no zero stream)
                    subprocess.call(["pkill", "-KILL", "-f", str(f["pattern"])])
        elif now - self.fault_t0 > float(f.get("dur", 99.0)):
            self.clear_fault()

    def clear_fault(self):
        if not self.cloud_on or not self.odom_on or not self.world.person_visible:
            rospy.logwarn("fake_robot: fault cleared (cloud / odom / person back)")
        self.cloud_on = self.odom_on = True
        self.world.person_visible = True
        if self.joy_pressed:
            self.send_joy(False)
        self.fault = None

    # ------------------------------------------------------------------ publishers
    def publish_odom(self, now):
        ox, oy, oyaw = self.world.odom
        m = Odometry()
        m.header.stamp = rospy.Time.from_sec(now)
        m.header.frame_id = "odom"
        m.child_frame_id = "base_link"
        m.pose.pose.position.x, m.pose.pose.position.y = ox, oy
        m.pose.pose.orientation.z = math.sin(oyaw / 2.0)
        m.pose.pose.orientation.w = math.cos(oyaw / 2.0)
        m.twist.twist.linear.x = self.world.v * self.world.odom_lin_scale
        m.twist.twist.angular.z = self.world.w * self.world.odom_yaw_scale
        self.pub_odom.publish(m)

    def publish_truth(self, now):
        w = self.world
        d = {"t": now, "robot": [w.robot[0], w.robot[1], w.robot[2], w.v, w.w],
             "person": list(w.person), "odom": list(w.odom), "cloud_on": self.cloud_on,
             "odom_on": self.odom_on, "person_visible": w.person_visible,
             "trial_id": self.trial_id if self.trial_active else None,
             "wd_trips": self.drive.watchdog_trips, "synthetic": True}
        self.pub_truth.publish(String(data=json.dumps(d)))

    def lidar_loop(self):
        period = self.lidar.period
        t_next = math.ceil(time.time() / period) * period + period
        fields = None
        while not rospy.is_shutdown():
            dt = t_next - time.time()
            if dt > 0:
                time.sleep(dt)
            t_end = t_next
            t_next += period
            if time.time() - t_end > 2 * period:           # overloaded host: skip, do not queue
                t_next = math.ceil(time.time() / period) * period
                continue
            with self.lock:
                if not self.cloud_on or len(self.world.hist_t) < 5:
                    continue
                xyz, ring, tp = self.lidar.scan(t_end, self.world, self.mount)
            data, fdef, step = fc.pack_cloud(xyz, ring, tp + self.cloud_stamp_offset,
                                             self.cloud_layout)
            if fields is None:
                fields = [PointField(name=n, offset=o, datatype=d, count=c)
                          for (n, o, d, c) in fdef]
            m = PointCloud2()
            m.header.stamp = rospy.Time.from_sec(max(t_end + self.cloud_stamp_offset, 0.001))
            m.header.frame_id = self.cloud_frame
            m.height, m.width = self.lidar.n_rings, self.lidar.n_cols
            m.fields = fields
            m.is_bigendian = False
            m.point_step = step
            m.row_step = step * self.lidar.n_cols
            m.is_dense = False
            m.data = data
            rest = t_end + self.cloud_delay - time.time()
            if rest > 0:
                time.sleep(rest)
            try:
                self.pub_cloud.publish(m)
            except rospy.ROSException:
                break

    def spin(self):
        th = threading.Thread(target=self.lidar_loop)
        th.daemon = True
        th.start()
        dt = 0.005
        t_odom = t_truth = t_joycmd = 0.0
        while not rospy.is_shutdown():
            now = rospy.get_time()
            with self.lock:
                self.world.step(now)
                self.run_fault(now)
                if self.t_reset is not None and now >= self.t_reset:
                    # between walks the operator drives the robot back to its mark with the
                    # joystick and the participant walks back: here both jump back
                    self.t_reset = None
                    self.clear_fault()
                    self.world.place_robot()
                    self.person_idle()
                if now >= t_odom:
                    t_odom = max(t_odom + self.odom_period, now - self.odom_period)
                    if self.odom_on:
                        self.publish_odom(now)
                if now >= t_truth:
                    t_truth = max(t_truth + 0.02, now - 0.02)
                    self.publish_truth(now)
                if self.joy_pressed and now - t_joycmd >= 0.05:
                    t_joycmd = now
                    self.pub_joycmd.publish(Twist())       # operator holds L1, sticks centred
            time.sleep(max(0.0005, dt - (rospy.get_time() - now)))


def main():
    rospy.init_node("fake_robot")
    FakeRobot().spin()


if __name__ == "__main__":
    main()
