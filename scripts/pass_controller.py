#!/usr/bin/env python3
"""Pass controller (T4): runs one trial per /hri/trial_request, identical in Gazebo and on the
real MOBOROBO. Thin rospy wrapper around ``hearing_pass.trial_logic.PassStateMachine``
(all logic, parameters and safety rules live there and in config/experiment.yaml).

  # Gazebo rehearsal (ground truth robot pose, scripted actor or kinematic person)
  rosrun moborobo_hri pass_controller.py _robot_pose_source:=sim_truth _person_source:=sim_script
  rosrun moborobo_hri pass_controller.py _robot_pose_source:=sim_truth _person_source:=sim_model

  # real robot (odometry + LiDAR person tracker on /person_pose, USB speaker)
  scripts/pass_controller.py _robot_pose_source:=odom _person_source:=topic _audio_mode:=aplay \
      _audio_device:=plughw:CARD=Device,DEV=0

  # Wizard-of-Oz fallback without a person estimate (operator triggers on /hri/manual_trigger)
  scripts/pass_controller.py _set:="trigger.mode=manual" _person_source:=none

Private parameters (defaults in brackets; numbers of the experiment come from the config):
  ~config             config file [repo config/experiment.yaml]
  ~set                overrides, list or space separated "a.b=v" strings [none]
  ~person_source      topic | sim_script | sim_model | none [topic]
                        topic: /person_pose (PointStamped, frame corridor|world or base_link)
                        sim_script: /corridor/human trajectory + sim clock (as approach_human.py)
                        sim_model: /gazebo/model_states model ~person_model
                        none: no person estimate (only with trigger.mode manual)
  ~robot_pose_source  sim_truth | odom [config robot_pose.source]
  ~audio_mode         log | aplay | remote | sound_play [config audio.mode]; remote: TCP server on
                      audio.remote_port for tools/laptop_audio_player.py (laptop speaker); robot
                      trials are refused while no player with every file is connected
  ~audio_device       ALSA device for aplay [config audio.aplay_device]
  ~manifest           stimuli manifest [config audio.manifest]
  ~cmd_vel_topic      [/cmd_vel]      ~odom_topic [config robot_pose.odom_topic]
  ~robot_model        [moborobo]      ~person_model [person_kinematic]
  ~odom_timeout_s     pose counts as lost when odometry is older than this [0.25]; must stay
                      above two /odom periods (check: rostopic hz /odom)
  ~brake_lookahead_s  actuation latency used for the stop_x braking [config robot.actuation_lag_s]
  ~k_cross ~k_heading path-follower gains [1.0, 3.0]
  ~events_backup      also write <out_dir>/events_trial_##.jsonl [true]
  ~start_check_tol    robot trials with odometry and a base_link person (LiDAR): refuse the
                      request when the participant (on the start line) is closer than
                      corridor.start_x - robot.start_x - tol, i.e. the robot stands ahead of its
                      start mark [0.15]; <= 0 disables the check
  ~allow_safety_overrides  let /hri/trial_request overrides change robot.v_robot_limit,
                      safety.*, stop_x, ... (never on the real robot) [false]
  ~person_holdoff_s   ignore /person_pose stamped earlier than trial start + this
                      [topic: 1.5 / tracking.rate, else 0]
  ~future_stamp_tol   reject /person_pose stamped further than this in the future [0.05]

Person estimates in base_link are transformed with the robot pose interpolated at the
measurement time (header.stamp), from a 1 s pose history. Wall fixes (/hri/wall_pose, JSON with
the scan stamp) are applied the same way: correction = robot_pose.wall_gain x (fit - pose at the
scan time). With robot_pose.wall_correction (odometry pose), a robot trial is refused when no
wall fix arrived in the last robot_pose.wall_fix_timeout_s, and the robot safety-stops
(pose_unverified) when none arrives for that long while it moves; trial_end.wall_fixes reports
the count and the corrections. /hri/abort text "timeout" (the runner's trial timeout) is logged as
abort reason timeout / outcome timeout; any other text as reason operator with the text as detail. Ctrl+C / SIGTERM: zeros are streamed on
/cmd_vel for 0.5 s and the running trial is aborted before the node shuts down; any exception in
the control loop does the same (abort reason controller_error) and the node keeps running.

Topics: subscribes /hri/trial_request, /hri/abort, /hri/manual_trigger, /joy, /person_pose,
/odom, /hri/wall_pose, /gazebo/model_states (sim); publishes /cmd_vel (only while a trial runs,
then 0.5 s of zeros, then silent), /hri/events, /hri/state (10 Hz). Writes
<out_dir>/trial_##.csv (SYNTHETIC_ prefix when the request has synthetic=true or out_dir starts
with SYNTHETIC_). See docs/reference/T4.md.
"""
import json
import math
import os
import signal
import sys
import threading
import time
import traceback

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "src"))

import rospy  # noqa: E402
import rospy.exceptions  # noqa: E402
from geometry_msgs.msg import PointStamped, Twist  # noqa: E402
from nav_msgs.msg import Odometry  # noqa: E402
from sensor_msgs.msg import Joy  # noqa: E402
from std_msgs.msg import Empty, String  # noqa: E402

from hearing_pass import io_formats as iof  # noqa: E402
from hearing_pass.audio import AudioError, AudioPlayer  # noqa: E402
from hearing_pass.audio_remote import RemoteAudioServer  # noqa: E402
from hearing_pass.home_drive import HomeDriveParams, home_drive_cmd  # noqa: E402
from hearing_pass.config import ConfigError, get, load_config, parse_set_args, validate  # noqa: E402
from hearing_pass.trial_logic import (JoyAbortMonitor, OdomPoseTracker,  # noqa: E402
                                      PassStateMachine, PersonEstimate, PoseHistory,
                                      external_abort, person_to_corridor,
                                      start_placement_problem)

REPO = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
CORRIDOR_FRAMES = ("corridor", "world")
ROBOT_FRAMES = ("base_link", "base_footprint")
ZERO_STREAM_S = 0.5          # zeros streamed on /cmd_vel at an emergency end / shutdown


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def _set_list(value):
    if value is None or value == "":
        return []
    if isinstance(value, (list, tuple)):
        return [str(v) for v in value]
    return str(value).split()


class ScriptedHuman(object):
    """Person from the scripted actor path in /corridor/human (make_corridor.py) + sim clock."""

    def __init__(self):
        h = rospy.get_param("/corridor/human", {})
        self.mode = h.get("mode", "none")
        self.x0, self.y = float(h.get("x", 0.0)), float(h.get("y", 0.0))
        self.speed, self.delay = float(h.get("speed", 0.0)), float(h.get("delay", 0.0))
        self.end_x = float(h.get("end_x", self.x0))

    def pose(self, t):
        if self.mode != "walking" or t <= self.delay:
            return self.x0, self.y
        return min(self.x0 + self.speed * (t - self.delay), self.end_x), self.y


class PassControllerNode(object):
    def __init__(self):
        cfg_path = rospy.get_param("~config", "") or None
        overrides = parse_set_args(_set_list(rospy.get_param("~set", [])))
        self.cfg = load_config(cfg_path, overrides=overrides)
        try:
            for w in validate(self.cfg):
                rospy.logwarn("config: %s", w)
        except ConfigError as exc:
            rospy.logerr("config is not usable (every trial will be refused): %s", exc)

        self.person_source = rospy.get_param("~person_source", "topic")
        self.pose_source = rospy.get_param("~robot_pose_source",
                                           get(self.cfg, "robot_pose.source", "odom"))
        self.audio_mode = rospy.get_param("~audio_mode", get(self.cfg, "audio.mode", "log"))
        self.audio_device = rospy.get_param("~audio_device",
                                            get(self.cfg, "audio.aplay_device", "default"))
        if self.audio_mode == "aplay" and str(self.audio_device or "default") == "default":
            rospy.logerr("audio: aplay device is 'default'. On the Orin that is most likely NOT "
                         "the USB speaker (aplay can exit 0 with no sound reaching the "
                         "participant). Set audio.aplay_device or launch audio_device:=<ALSA "
                         "name from aplay -L> and check with robot_session.sh sound.")
        self.robot_model = rospy.get_param("~robot_model", "moborobo")
        self.person_model = rospy.get_param("~person_model", "person_kinematic")
        self.odom_timeout = float(rospy.get_param("~odom_timeout_s", 0.25))
        self.events_backup = bool(rospy.get_param("~events_backup", True))
        if self.person_source not in ("topic", "sim_script", "sim_model", "none"):
            raise ValueError("~person_source must be topic|sim_script|sim_model|none")
        if self.pose_source not in ("sim_truth", "odom"):
            raise ValueError("~robot_pose_source must be sim_truth|odom")
        if self.person_source == "none" and get(self.cfg, "trigger.mode", "auto") != "manual":
            raise ValueError("~person_source none needs trigger.mode manual")
        if self.person_source == "none" and self.pose_source == "odom":
            rospy.logerr("~person_source none on the robot: NO person-based safety (protected "
                         "zone, lost person). Only the operator (joystick / e-stop) protects the "
                         "participant. The pass completes at the fixed x goal_x + ahead_margin.")
        self.start_check_tol = float(rospy.get_param("~start_check_tol", 0.15))
        self.wall_gain = float(get(self.cfg, "robot_pose.wall_gain", 0.0))
        self.wall_correction = bool(get(self.cfg, "robot_pose.wall_correction", False))
        wft = get(self.cfg, "robot_pose.wall_fix_timeout_s", None)
        self.wall_fix_timeout = (float(wft) if (self.pose_source == "odom" and self.wall_correction
                                                and wft is not None) else None)
        if self.pose_source == "odom" and not self.wall_correction:
            rospy.logwarn("robot_pose.wall_correction is false: the lateral pose (wall margin "
                          "check, path) is odometry only; a 1 deg placement error is ~9 cm at "
                          "x = 5 m")
        self.future_stamp_tol = float(rospy.get_param("~future_stamp_tol", 0.05))
        rate = float(get(self.cfg, "tracking.rate", 10.0) or 10.0)
        holdoff = rospy.get_param("~person_holdoff_s",
                                  1.5 / rate if self.person_source == "topic" else 0.0)

        # audio (sound_play / missing aplay -> clear error at start-up, never mid-trial)
        self.remote_audio = None
        if self.audio_mode == "remote":
            logf = {"info": rospy.loginfo, "warn": rospy.logwarn, "error": rospy.logerr}
            self.remote_audio = RemoteAudioServer(
                REPO, port=int(get(self.cfg, "audio.remote_port", 5577)),
                log=lambda level, text: logf.get(level, rospy.loginfo)(text))
            self.audio_device = "laptop:%d" % self.remote_audio.port
        self.audio = AudioPlayer(self.audio_mode, device=self.audio_device, clock=rospy.get_time,
                                 remote=self.remote_audio,
                                 latency_s=float(get(self.cfg, "audio.remote_latency_s", 0.0)))
        self.manifest, self.manifest_hash = self._load_manifest()
        if self.manifest is not None:
            for prob in self.audio.prepare(self.manifest.stimuli):
                rospy.logwarn("audio: %s", prob)
        if self.remote_audio is not None:
            if self.manifest is not None:
                self.remote_audio.set_manifest(self.manifest)
            self.remote_audio.start()

        self.sm = PassStateMachine(
            self.cfg, audio=self.audio, require_person=(self.person_source != "none"),
            k_cross=float(rospy.get_param("~k_cross", 1.0)),
            k_heading=float(rospy.get_param("~k_heading", 3.0)),
            brake_lookahead_s=float(rospy.get_param(
                "~brake_lookahead_s", get(self.cfg, "robot.actuation_lag_s", 0.0) or 0.0)),
            stimuli=None if self.manifest is None else list(self.manifest.stimuli.values()),
            allow_safety_overrides=bool(rospy.get_param("~allow_safety_overrides", False)),
            person_holdoff_s=float(holdoff), future_stamp_tol=self.future_stamp_tol,
            wall_fix_timeout_s=self.wall_fix_timeout)

        self.lock = threading.Lock()
        self.requests = []
        self.aborts = []
        self.manual_triggers = 0
        self.joy = JoyAbortMonitor()
        self.pose_hist = PoseHistory(keep_s=1.0, max_back_s=0.5)
        self.n_errors = 0
        self._zeros_sent = False
        self.robot = None            # (x, y, yaw, v, t_rx) sim_truth
        self._odom_ref = None        # (t, x, y): speed from the position when /odom has no twist
        self._odom_v_pos = 0.0
        self.person_msg = None       # (frame, x, y, stamp)
        self.person_model_pose = None
        self.odom = None             # (x, y, yaw, v, t_rx)
        self.tracker = OdomPoseTracker()
        self.last_wall_stamp = None  # scan stamp of the newest good wall fit received
        self.last_wall_fit = None    # (stamp, y, yaw) corridor frame, for the start-pose check
        # robot trial refused unless the wall fit puts the robot on its start mark (y, heading)
        self.start_y_tol = float(rospy.get_param("~start_y_tol", 0.10))
        self.start_yaw_tol = math.radians(float(rospy.get_param("~start_yaw_tol_deg", 5.0)))
        self.wall_fixes = []         # fused fixes (stamp, dy, dyaw), handed to the sm in the loop
        self.human = ScriptedHuman() if self.person_source == "sim_script" else None
        self.writer = None
        self.backup = None
        self._warned_frames = set()

        self.pub_cmd = rospy.Publisher(rospy.get_param("~cmd_vel_topic", "/cmd_vel"), Twist,
                                       queue_size=1)
        self.pub_events = rospy.Publisher("/hri/events", String, queue_size=50)
        self.pub_state = rospy.Publisher("/hri/state", String, queue_size=1)
        rospy.Subscriber("/hri/trial_request", String, self.on_request, queue_size=10)
        rospy.Subscriber("/hri/abort", String, self.on_abort, queue_size=10)
        rospy.Subscriber("/hri/manual_trigger", Empty, self.on_manual, queue_size=10)
        # operator test console (scripts/operator_console.py): side chosen at the message
        # trigger ("L"/"R" = side + trigger), home pose save / drive back to it
        self.manual_sides = []
        self.home_cmds = []
        self.home_wall = None
        self.home = self._load_home()
        self.home_phase = None           # None = idle, else "drive" / "align"
        self.home_t0 = None
        self.home_params = HomeDriveParams()
        rospy.Subscriber("/hri/manual_side", String, self.on_manual_side, queue_size=10)
        rospy.Subscriber("/hri/home", String, self.on_home, queue_size=10)
        # sync chime / test sound through the controller's player (remote mode: the laptop);
        # request {"id", "kind": "sync_chime" | "test"} -> /hri/audio_status {"id", "played", ...}
        self.pub_audio_status = rospy.Publisher("/hri/audio_status", String, queue_size=5)
        rospy.Subscriber("/hri/audio_request", String, self.on_audio_request, queue_size=5)
        if get(self.cfg, "safety.joystick_abort", True):
            rospy.Subscriber(get(self.cfg, "safety.joystick_topic", "/joy"), Joy, self.on_joy,
                             queue_size=10)
        if self.person_source == "topic":
            rospy.Subscriber("/person_pose", PointStamped, self.on_person, queue_size=5)
        if self.pose_source == "odom":
            rospy.Subscriber(rospy.get_param("~odom_topic",
                                             get(self.cfg, "robot_pose.odom_topic", "/odom")),
                             Odometry, self.on_odom, queue_size=20)
            if self.wall_correction:
                rospy.Subscriber("/hri/wall_pose", String, self.on_wall, queue_size=5)
        if self.pose_source == "sim_truth" or self.person_source == "sim_model":
            from gazebo_msgs.msg import ModelStates
            rospy.Subscriber("/gazebo/model_states", ModelStates, self.on_model_states,
                             queue_size=1)
        rospy.loginfo("pass_controller: person=%s pose=%s audio=%s (%s) trigger=%s v_robot=%.2f "
                      "limit=%.2f", self.person_source, self.pose_source, self.audio_mode,
                      self.audio_device, get(self.cfg, "trigger.mode"),
                      float(get(self.cfg, "robot.v_robot")),
                      float(get(self.cfg, "robot.v_robot_limit")))

    def _load_manifest(self):
        try:
            from hearing_pass.stimuli import load_manifest, manifest_path_from_config
        except ImportError as exc:
            if self.audio_mode in ("aplay", "remote"):
                raise
            rospy.logwarn("stimuli module not available (%s): log-mode fallback timings", exc)
            return None, None
        path = rospy.get_param("~manifest", "") or manifest_path_from_config(self.cfg)
        try:
            m = load_manifest(path, check_files=(self.audio_mode in ("aplay", "remote")))
        except Exception as exc:
            if self.audio_mode in ("aplay", "remote"):
                raise
            rospy.logwarn("manifest not loaded (%s): log-mode fallback timings", exc)
            return None, None
        if m.any_placeholder():
            rospy.logwarn("stimuli manifest uses PLACEHOLDER audio / timings (%s)",
                          ", ".join(m.placeholder_ids()))
        try:
            h = m.hash()
        except Exception:
            h = None
        return m, h

    # ------------------------------------------------------------------ callbacks
    def on_request(self, msg):
        try:
            req = json.loads(msg.data)
        except ValueError:
            req = msg.data
        with self.lock:
            self.requests.append(req)

    def on_abort(self, msg):
        reason, detail = external_abort(msg.data)
        with self.lock:
            self.aborts.append((reason, detail))

    def on_manual_side(self, msg):
        with self.lock:
            self.manual_sides.append(str(msg.data).strip().upper()[:1])

    def on_home(self, msg):
        with self.lock:
            self.home_cmds.append(str(msg.data).strip().lower())

    HOME_FILE = os.path.expanduser("~/.ros/hri_home_pose.json")

    def _load_home(self):
        try:
            with open(self.HOME_FILE) as f:
                d = json.load(f)
            home = (float(d["x"]), float(d["y"]), float(d["yaw"]))
            self.home_wall = (None if d.get("wall_y") is None
                              else (float(d["wall_y"]), float(d["wall_yaw"])))
            return home
        except Exception:
            self.home_wall = None
            return None

    def _home_status(self, text, **kw):
        d = {"event": "home", "text": text}
        d.update(kw)
        rospy.loginfo("home: %s", text)
        self.pub_events.publish(String(data=json.dumps(d)))

    def _home_relative_pose(self, now, odom):
        """Pose relative to HOME in the home's corridor-aligned frame. Along the corridor from
        odometry; lateral offset and heading from the LiDAR wall fit when a fresh one exists and
        the home has one (odometry heading drifted ~14 deg over a few walks and joystick moves on
        the robot, 2026-12-09), else from odometry."""
        hx, hy, hyaw = self.home
        dx, dy = odom[0] - hx, odom[1] - hy
        c, s = math.cos(hyaw), math.sin(hyaw)
        x_rel, y_rel = c * dx + s * dy, -s * dx + c * dy
        yaw_rel = math.atan2(math.sin(odom[2] - hyaw), math.cos(odom[2] - hyaw))
        with self.lock:
            wf = self.last_wall_fit
        if self.home_wall is not None and wf is not None and now - wf[0] <= 0.5:
            y_rel = wf[1] - self.home_wall[0]
            yaw_rel = math.atan2(math.sin(wf[2] - self.home_wall[1]),
                                 math.cos(wf[2] - self.home_wall[1]))
        return (x_rel, y_rel, yaw_rel)

    def home_step(self, now, cmds):
        """Operator home commands ("set", "go", "stop") and the drive back to the home pose
        (between trials only). Returns True while it is driving (it published /cmd_vel)."""
        with self.lock:
            odom = self.odom
        for c in cmds:
            if c == "set":
                if odom is None:
                    self._home_status("no /odom: home not saved")
                    continue
                self.home = (odom[0], odom[1], odom[2])
                with self.lock:
                    wf = self.last_wall_fit
                self.home_wall = (None if wf is None or now - wf[0] > 1.0
                                  else (float(wf[1]), float(wf[2])))
                try:
                    d = os.path.dirname(self.HOME_FILE)
                    if not os.path.isdir(d):
                        os.makedirs(d)
                    with open(self.HOME_FILE, "w") as f:
                        json.dump({"x": self.home[0], "y": self.home[1], "yaw": self.home[2],
                                   "wall_y": None if self.home_wall is None else self.home_wall[0],
                                   "wall_yaw": None if self.home_wall is None
                                   else self.home_wall[1], "t": now}, f)
                except Exception as e:
                    rospy.logwarn("home: could not save %s: %s", self.HOME_FILE, e)
                self._home_status("home saved%s" % (
                    "" if self.home_wall else " (NO wall fix: heading from odometry only)"),
                    x=self.home[0], y=self.home[1], yaw_deg=math.degrees(self.home[2]),
                    wall=self.home_wall)
            elif c == "go":
                if self.sm.running:
                    self._home_status("trial running: end it first (abort)")
                elif self.home is None:
                    self._home_status("no home pose saved (press the set-home key first)")
                elif odom is None or now - odom[4] > 0.5:
                    self._home_status("no fresh /odom: cannot drive home")
                else:
                    self.home_phase, self.home_t0 = "drive", now
                    self._home_status("driving back to home")
            elif c == "stop" and self.home_phase is not None:
                self.home_phase = None
                self.pub_cmd.publish(Twist())
                self._home_status("home drive stopped")
        if self.home_phase is None:
            return False
        stop_reason = None
        if self.sm.running:
            stop_reason = "trial started"
        elif self.joy.held:
            stop_reason = "joystick takeover"
        elif odom is None or now - odom[4] > 0.5:
            stop_reason = "odometry lost"
        elif now - self.home_t0 > 90.0:
            stop_reason = "timeout (90 s)"
        if stop_reason is not None:
            self.home_phase = None
            self.pub_cmd.publish(Twist())
            self._home_status("home drive stopped: " + stop_reason)
            return False
        v, w, phase, info = home_drive_cmd(self._home_relative_pose(now, odom),
                                           (0.0, 0.0, 0.0), self.home_params, self.home_phase)
        if phase == "done":
            self.home_phase = None
            self.pub_cmd.publish(Twist())
            self._home_status("at home (%.0f mm, %.1f deg)" % (info["dist"] * 1000,
                                                               math.degrees(info["yaw_err"])))
            return False
        self.home_phase = phase
        t = Twist()
        t.linear.x, t.angular.z = v, w
        self.pub_cmd.publish(t)
        return True

    def on_manual(self, _msg):
        with self.lock:
            self.manual_triggers += 1

    def on_joy(self, msg):
        b = list(msg.buttons)
        with self.lock:
            if self.joy.update(b):
                self.aborts.append(("joystick", "joy buttons %s" % b[:5]))

    def on_person(self, msg):
        rx = rospy.get_time()
        stamp = msg.header.stamp.to_sec() or rx
        if stamp > rx + self.future_stamp_tol:
            # sensor / driver clock ahead of the ROS clock: such an estimate would never look
            # stale, so it is dropped (the safety layer then stops on a stale / lost person)
            rospy.logerr_throttle(2.0, "/person_pose stamped %.3f s in the future: dropped "
                                  "(LiDAR driver clock? rslidar use_lidar_clock must be false)"
                                  % (stamp - rx))
            return
        if rx - stamp > 1.0:
            rospy.logwarn_throttle(2.0, "/person_pose is %.2f s old on arrival" % (rx - stamp))
        with self.lock:
            self.person_msg = (msg.header.frame_id.lstrip("/"), msg.point.x, msg.point.y, stamp)

    def on_odom(self, msg):
        p = msg.pose.pose
        rx = rospy.get_time()
        t = msg.header.stamp.to_sec()
        if not t or abs(t - rx) > 1.0:
            t = rx
        x, y, yaw = p.position.x, p.position.y, yaw_of(p.orientation)
        v = msg.twist.twist.linear.x
        with self.lock:
            # the MOBOROBO /odom (inverse_kinematics_node) leaves the twist at 0 (measured
            # 2026-12-09): then the forward speed comes from the position over >= 0.1 s
            prev = self._odom_ref
            w_odom = getattr(getattr(msg.twist.twist, "angular", None), "z", 0.0)
            if v == 0.0 and w_odom == 0.0:
                if prev is None or t - prev[0] > 0.5 or t < prev[0]:
                    self._odom_ref = (t, x, y)
                    v = 0.0 if prev is None else self._odom_v_pos
                elif t - prev[0] >= 0.1:
                    v = ((x - prev[1]) * math.cos(yaw) + (y - prev[2]) * math.sin(yaw))                         / (t - prev[0])
                    self._odom_v_pos = v
                    self._odom_ref = (t, x, y)
                else:
                    v = self._odom_v_pos
            self.odom = (x, y, yaw, v, rx)
            if self.tracker.pose is not None:
                self.pose_hist.add(t, self.tracker.update(self.odom[:3]))

    def on_wall(self, msg):
        fit = iof.parse_wall_pose(msg.data)
        if fit is None or fit["quality"] <= 0.0:
            return
        rx = rospy.get_time()
        if fit["stamp"] > rx + self.future_stamp_tol:
            rospy.logerr_throttle(2.0, "/hri/wall_pose stamped %.3f s in the future: dropped"
                                  % (fit["stamp"] - rx))
            return
        with self.lock:
            if self.last_wall_stamp is None or fit["stamp"] > self.last_wall_stamp:
                self.last_wall_stamp = fit["stamp"]
                self.last_wall_fit = (fit["stamp"], fit["y"], fit["yaw"])
            if self.tracker.pose is None or not self.sm.running:
                return
            # correction against the pose AT THE SCAN TIME (latency compensation); a scan older
            # than the pose history (or from before the odometry reset) is not used
            ref = self.pose_hist.at(fit["stamp"]) if len(self.pose_hist) else None
            if ref is None or fit["stamp"] < (self.sm.t_start or 0.0):
                return
            d = self.tracker.fuse_wall(fit["y"], fit["yaw"], self.wall_gain, ref_pose=ref)
            if d is not None:
                self.pose_hist.shift(d[0], d[1])
                self.wall_fixes.append((fit["stamp"], d[0], d[1]))   # -> sm in step_once

    def on_model_states(self, m):
        now = rospy.get_time()
        with self.lock:
            for name, pose, tw in zip(m.name, m.pose, m.twist):
                if name == self.robot_model:
                    yaw = yaw_of(pose.orientation)
                    v = tw.linear.x * math.cos(yaw) + tw.linear.y * math.sin(yaw)
                    self.robot = (pose.position.x, pose.position.y, yaw, v, now)
                    if self.pose_source == "sim_truth":
                        self.pose_hist.add(now, self.robot[:3])
                elif name == self.person_model:
                    self.person_model_pose = (pose.position.x, pose.position.y, now)

    # ------------------------------------------------------------------ inputs
    def robot_pose(self, now):
        """((x, y, yaw) or None, v or None) in the corridor frame."""
        if self.pose_source == "sim_truth":
            if self.robot is None or now - self.robot[4] > self.odom_timeout:
                return None, None
            return self.robot[:3], self.robot[3]
        if self.odom is None or self.tracker.pose is None or now - self.odom[4] > self.odom_timeout:
            return None, None
        return tuple(self.tracker.pose), self.odom[3]

    def person(self, now, pose):
        if self.person_source == "sim_script":
            x, y = self.human.pose(now)
            return PersonEstimate(x, y, now)
        if self.person_source == "sim_model":
            if self.person_model_pose is None:
                return None
            return PersonEstimate(*self.person_model_pose)
        if self.person_source == "topic" and self.person_msg is not None:
            frame, x, y, stamp = self.person_msg
            if frame in CORRIDOR_FRAMES:
                return PersonEstimate(x, y, stamp)
            if frame in ROBOT_FRAMES:
                if pose is None:
                    return None
                # robot pose at the MEASUREMENT time (the robot moves during the scan age)
                p_meas = self.pose_hist.at(stamp) if len(self.pose_hist) else pose
                if p_meas is None:
                    return None
                cx, cy = person_to_corridor(x, y, p_meas)
                return PersonEstimate(cx, cy, stamp)
            if frame not in self._warned_frames:
                self._warned_frames.add(frame)
                rospy.logwarn("/person_pose frame '%s' not supported (use corridor or base_link)",
                              frame)
        return None

    # ------------------------------------------------------------------ trial files
    def start_trial(self, now, req):
        entry = placeholder = None
        if isinstance(req, dict) and self.manifest is not None:
            entry = self.manifest.get(req.get("stimulus_id"))
            if entry is not None:
                placeholder = self.manifest.is_placeholder(entry)
        out_dir = req.get("out_dir") if isinstance(req, dict) else None
        synthetic = bool(isinstance(req, dict) and req.get("synthetic")) or (
            bool(out_dir) and os.path.basename(os.path.normpath(out_dir)).startswith(
                iof.SYNTHETIC_PREFIX))
        extra = {"person_source": self.person_source, "robot_pose_source": self.pose_source,
                 "audio_device": self.audio_device, "synthetic": synthetic,
                 "manifest": None if self.manifest is None else self.manifest.path,
                 "manifest_hash": self.manifest_hash}
        problems = [] if out_dir else ["out_dir missing: nowhere to write the trial file"]
        with self.lock:
            joy_held = self.joy.held
            self.wall_fixes = []                 # fused into the previous trial's pose
        if joy_held:
            problems.append("joystick takeover button held (L1 / buttons 0-3): release it "
                            "before the trial")
        problems += self._placement_problems(now, req)
        problems += self._wall_fix_problems(now, req)
        problems += self._remote_audio_problems(req)
        problems += self._start_pose_problems(now, req)
        events = self.sm.start(now, req, entry, placeholder=placeholder, extra_params=extra,
                               problems=problems)
        if self.sm.running:
            with self.lock:
                if self.last_wall_stamp is not None:
                    self.sm.note_wall_fix(self.last_wall_stamp)   # alive before the start
            if self.person_source == "sim_script":
                self.human = ScriptedHuman()          # re-read /corridor/human every trial
            if self.pose_source == "odom":
                c = self.sm.cfg
                start = (float(get(c, "robot.start_x")), float(get(c, "robot.start_y")), 0.0)
                with self.lock:
                    self.tracker.reset(start, None if self.odom is None else self.odom[:3])
                    self.pose_hist.clear()
                    self.pose_hist.add(now, start)
            try:
                if not os.path.isdir(out_dir):
                    os.makedirs(out_dir)
                wi = int(req["walk_index"])
                path = os.path.join(out_dir, iof.trial_csv_name(wi, synthetic))
                if os.path.exists(path):
                    old = "%s.replaced_%s" % (path, time.strftime("%Y%m%d_%H%M%S"))
                    os.rename(path, old)
                    rospy.logwarn("%s existed: kept as %s", path, old)
                self.writer = iof.CsvWriter(path, iof.TRIAL_COLUMNS)
                if self.events_backup:
                    bpath = os.path.join(out_dir, iof.synthetic_name(
                        "events_trial_%02d.jsonl" % wi, synthetic))
                    self.backup = open(bpath, "a")
                rospy.loginfo("trial %s started -> %s", self.sm.trial_id, path)
            except (OSError, IOError, ValueError) as exc:
                rospy.logerr("cannot write trial file in %s: %s", out_dir, exc)
                events += self.sm.abort(now, "request_invalid", "cannot write trial file: %s" % exc)
        return events

    def _placement_problems(self, now, req):
        """Robot trial with a LiDAR (base_link) person: is the robot on its start mark?"""
        if (self.start_check_tol <= 0.0 or self.person_source != "topic"
                or self.pose_source != "odom"
                or not isinstance(req, dict) or req.get("type") != "robot"):
            return []
        with self.lock:
            pm = self.person_msg
        if pm is not None and pm[0] not in ROBOT_FRAMES:
            return []                      # corridor-frame person (sim): nothing to check
        rel_x = None
        if pm is not None and now - pm[3] <= 0.5:
            rel_x = pm[1]
        prob = start_placement_problem(rel_x, self.cfg, self.start_check_tol)
        return [] if prob is None else [prob]

    def _start_pose_problems(self, now, req):
        """Odometry + wall correction: the path starts at (robot.start_x, robot.start_y) heading
        along the corridor. A robot placed off the line or turned makes the path follower turn
        hard at walking-pace speed (2026-12-09: 17 cm off -> 26 deg turn at the start, then a
        pose_unverified stop). Refuse with how far to move / turn it."""
        if (self.wall_fix_timeout is None or not isinstance(req, dict)
                or req.get("type") != "robot"):
            return []
        with self.lock:
            fit = self.last_wall_fit
        if fit is None or now - fit[0] > 1.0:
            return []                      # no recent fix: _wall_fix_problems refuses already
        dy = fit[1] - float(get(self.cfg, "robot.start_y", 0.0))
        out = []
        if abs(dy) > self.start_y_tol:
            out.append("robot not on its start line: %.0f cm %s of it (LiDAR wall fit); move it "
                       "%.0f cm to the %s (tolerance %.0f cm)"
                       % (abs(dy) * 100, "left" if dy > 0 else "right", abs(dy) * 100,
                          "right" if dy > 0 else "left", self.start_y_tol * 100))
        if abs(fit[2]) > self.start_yaw_tol:
            out.append("robot turned %.1f deg %s: turn it %s until parallel to the walls "
                       "(tolerance %.1f deg)"
                       % (abs(math.degrees(fit[2])), "left" if fit[2] > 0 else "right",
                          "right" if fit[2] > 0 else "left", math.degrees(self.start_yaw_tol)))
        return out

    def _remote_audio_problems(self, req):
        """Remote audio: refuse a trial with a message while the laptop player is not connected
        or lacks a file (it would run silent)."""
        if (self.remote_audio is None or not isinstance(req, dict)
                or req.get("type") == "catch"):
            return []
        return self.remote_audio.problems()

    def on_audio_request(self, msg):
        """Play the sync chime (or a test sound) on the controller's player and answer on
        /hri/audio_status (waits for the remote player's acknowledgement, max 3 s)."""
        try:
            req = json.loads(msg.data)
        except ValueError:
            req = {}
        rid = req.get("id") if isinstance(req, dict) else None
        f = None if self.manifest is None else self.manifest.sync_chime_file
        out = {"id": rid, "kind": req.get("kind") if isinstance(req, dict) else None,
               "mode": self.audio_mode, "device": self.audio_device, "file": f,
               "played": False, "t": None, "detail": None}
        if self.sm.running:
            out["detail"] = "a trial is running"
        elif self.audio_mode == "log":
            out["detail"] = "audio mode log: nothing played"
        else:
            res = self.audio.play_file(f, label="sync_chime")
            out["t"] = res.get("onset")
            if res.get("error"):
                out["detail"] = res["error"]
            elif self.remote_audio is not None:
                ack = self.remote_audio.wait_ack(res.get("remote_id"), 3.0)
                out["played"] = bool(ack and ack.get("ok"))
                out["detail"] = "ok" if out["played"] else (
                    (ack or {}).get("error") or "no acknowledgement from the laptop player")
            else:
                out["played"], out["detail"] = True, "started"
        self.pub_audio_status.publish(String(data=json.dumps(out, sort_keys=True)))

    def _wall_fix_problems(self, now, req):
        """Robot trial on odometry + wall correction: refuse it without a recent wall fix (the
        lateral pose and the wall_margin check depend on it; a placement heading error of 1 deg
        alone is ~9 cm at x = 5 m)."""
        if (self.wall_fix_timeout is None or not isinstance(req, dict)
                or req.get("type") != "robot"):
            return []
        with self.lock:
            last = self.last_wall_stamp
        if last is not None and now - last <= self.wall_fix_timeout:
            return []
        return ["no LiDAR wall fix in the last %.1f s (robot_pose.wall_correction): is "
                "lidar_person_tracker running with tracking.wall_fit true, and does it see both "
                "walls? (%s)" % (self.wall_fix_timeout, "none received" if last is None else
                                 "last %.1f s ago" % (now - last))]

    def zero_stream(self, duration=ZERO_STREAM_S):
        """Publish zero Twists for ``duration`` s with wall-clock sleeps (works while rospy is
        shutting down, where rospy.sleep raises)."""
        t_end = time.time() + float(duration)
        while True:
            try:
                self.pub_cmd.publish(Twist())
            except Exception:
                pass
            if time.time() >= t_end:
                break
            time.sleep(0.05)

    def emergency_end(self, detail, reason="controller_error"):
        """Stop the robot and end a running trial after an exception / interrupt."""
        try:
            self.pub_cmd.publish(Twist())
        except Exception:
            pass
        events = []
        try:
            events = self.sm.fail(rospy.get_time(), detail, reason)
        except Exception:
            rospy.logerr("pass_controller: could not end the trial cleanly:\n%s",
                         traceback.format_exc())
        try:
            self.publish_events(events)
        except Exception:
            pass
        try:
            self.audio.stop()
        except Exception:
            pass
        try:
            self.close_files()
        except Exception:
            self.writer = self.backup = None

    def close_files(self):
        if self.writer is not None:
            self.writer.close()
            self.writer = None
        if self.backup is not None:
            self.backup.close()
            self.backup = None

    def publish_events(self, events):
        for ev in events:
            text = iof.event_to_json(ev)
            self.pub_events.publish(String(data=text))
            if self.backup is not None:
                self.backup.write(text + "\n")
                self.backup.flush()
            if ev["event"] in ("safety_stop", "abort", "audio_error"):
                rospy.logwarn("event %s", text)
            elif ev["event"] in ("trigger", "trial_end", "pass_complete", "robot_start"):
                rospy.loginfo("event %s", text)

    # ------------------------------------------------------------------ main loop
    def step_once(self, now, t_state):
        """One control iteration (inputs, state machine, /cmd_vel, files, events)."""
        events = []
        with self.lock:
            requests, self.requests = self.requests, []
            aborts, self.aborts = self.aborts, []
            n_manual, self.manual_triggers = self.manual_triggers, 0
            sides, self.manual_sides = self.manual_sides, []
            home_cmds, self.home_cmds = self.home_cmds, []
            joy_held = self.joy.held
            fixes, self.wall_fixes = self.wall_fixes, []
        for stamp, dy, dyaw in fixes:
            self.sm.note_wall_fix(stamp, dy, dyaw)
        for req in requests:
            if self.sm.running:
                rospy.logwarn("trial %s still running: request ignored", self.sm.trial_id)
                continue
            self.close_files()
            events += self.start_trial(now, req)
        if aborts and self.home_phase is not None:
            home_cmds.append("stop")
        for reason, detail in aborts:
            events += self.sm.abort(now, reason, detail)
        if joy_held and self.sm.running:
            # level, not edge: a button held during the trial means the operator is driving
            events += self.sm.abort(now, "joystick", "takeover button held")
        with self.lock:
            pose, v = self.robot_pose(now)
            person = self.person(now, pose)
        for _ in range(n_manual):
            if self.sm.manual:
                events += self.sm.manual_trigger(now)
            else:
                rospy.logwarn("manual trigger ignored (trigger.mode is not manual)")
        for side in sides:
            # operator console: L / R = pass on that side AND trigger the message now
            if side not in ("L", "R") or not self.sm.manual:
                continue
            if self.sm.set_side(now, side):
                events += self.sm.manual_trigger(now)
            else:
                rospy.logwarn("side key %s ignored (only while driving straight, before the "
                              "message)", side)
        homing = self.home_step(now, home_cmds)
        cmd, ev = self.sm.step(now, pose, v, person)
        events += ev
        if cmd.publish and not homing:
            t = Twist()
            t.linear.x, t.angular.z = cmd.v, cmd.w
            self.pub_cmd.publish(t)
        if self.sm.row is not None and self.writer is not None:
            self.writer.write_row(self.sm.row)
        self.publish_events(events)
        if self.sm.ended or not self.sm.active:
            self.close_files()
        if now - t_state >= 0.1 - 1e-6 or now < t_state:
            t_state = now
            self.pub_state.publish(String(data=json.dumps(self.sm.state_message(now))))
        return t_state

    def run(self):
        rate_hz = float(get(self.cfg, "robot.control_rate"))
        rate = rospy.Rate(rate_hz)
        t_state = -1e9
        while not rospy.is_shutdown():
            now = rospy.get_time()
            try:
                t_state = self.step_once(now, t_state)
            except Exception as exc:     # never die mid-trial: stop the robot, end the trial
                self.n_errors += 1
                rospy.logerr("pass_controller: exception in the control loop (trial %s aborted)"
                             ":\n%s", self.sm.trial_id, traceback.format_exc())
                self.emergency_end("%s: %s" % (type(exc).__name__, exc))
            try:
                rate.sleep()
            except rospy.exceptions.ROSTimeMovedBackwardsException:
                pass  # /gazebo/reset_simulation

    def interrupted(self, why):
        """Ctrl+C / SIGTERM (before rospy shuts down): stop the robot, abort, stream zeros."""
        rospy.logwarn("pass_controller: %s: stopping the robot", why)
        was_active = self.sm.active
        if self.sm.running:
            self.emergency_end(why, "operator")
        if was_active:
            self.zero_stream()
        self._zeros_sent = True

    def on_shutdown(self):
        """rospy shutdown hook (rosnode kill, master gone). The publishers are still open here,
        but rospy.sleep no longer works: zeros are streamed with time.sleep."""
        was_active = self.sm.active
        if self.sm.running:
            self.emergency_end("node shutdown", "operator")
        if was_active and not self._zeros_sent:
            self.zero_stream()
        try:
            self.audio.stop(wait_s=0.2)
        except Exception:
            pass
        if self.remote_audio is not None:
            self.remote_audio.close()
        self.close_files()


def _sigterm(_signum, _frame):
    raise KeyboardInterrupt("SIGTERM")


def main():
    # disable_signals: Ctrl+C / SIGTERM raise KeyboardInterrupt here, while the publishers still
    # work, so the robot is stopped BEFORE rospy shuts down
    rospy.init_node("pass_controller", disable_signals=True)
    signal.signal(signal.SIGTERM, _sigterm)
    try:
        node = PassControllerNode()
    except (AudioError, ConfigError, ValueError, ImportError) as exc:
        rospy.logfatal("pass_controller cannot start: %s", exc)
        rospy.signal_shutdown("start-up error")
        sys.exit(1)
    rospy.on_shutdown(node.on_shutdown)
    try:
        node.run()
    except KeyboardInterrupt as exc:
        node.interrupted("interrupted (%s)" % (exc or "SIGINT"))
    finally:
        rospy.signal_shutdown("pass_controller exit")


if __name__ == "__main__":
    main()
