#!/usr/bin/env python3
"""SIM-ONLY reactive kinematic person for Gazebo rehearsals (task T5).

Moves the Gazebo model ``person_kinematic`` (spawned by ``make_corridor.py --human kinematic``)
with /gazebo/set_model_state at ``~rate`` Hz (default 50) and publishes its centre on
/person_pose (geometry_msgs/PointStamped, frame ``corridor``), like the LiDAR tracker does on
the robot. The behaviour (walking speed, reaction latency, lateral shift per message, wrong side,
slowing down) comes from ``person_sim`` in config/experiment.yaml and is computed by the ROS-free
``hearing_pass.person_sim``. ALL these values are illustrative assumptions for simulation only;
nothing this node produces is a result.

Per trial (docs/INTERFACES.md section 3):
- /hri/trial_request (or its ``trial_request`` echo on /hri/events) is remembered, for its
  ``overrides`` (``person_sim.*`` config keys, e.g. ``{"person_sim.v_h": 0.9}``) and an optional
  top-level ``"person_sim": {...}`` dict (extra SIM-ONLY knobs, e.g. ``{"mode": "step_into_path"}``).
- ``trial_start`` on /hri/events: a new walk with a seed derived from the trial id
  (``person_sim.trial_seed(trial_id, ~seed_base)``); the person starts walking from
  ``person_sim.start_x / start_y`` ``start_delay_s`` (default 1.0 s) later.
- ``message_onset``: the person reacts after the drawn latency.
- publishes ``person_response`` on /hri/events when the response starts, or at ``trial_end``
  (``responded: false``) if there was none (catch trial, no trigger), so every trial logs the
  drawn values (seed, v_h, ...).
- /gazebo/reset_simulation (sim time jumps back): the person goes back to the start and waits.

Usage (normally started by launch/experiment_sim.launch):
  rosrun moborobo_hri person_model.py
  rosrun moborobo_hri person_model.py _mode:=step_into_path _step_at_x:=3.0
  rosrun moborobo_hri person_model.py _set:="person_sim.v_h=0.8 person_sim.p_wrong_side=0.0"

Private parameters:
  ~config       config file (default <repo>/config/experiment.yaml)
  ~set          config overrides "a.b=value ..." (string, space/comma separated, or a list)
  ~rate         update rate, Hz (default 50)
  ~model_name   Gazebo model to move (default person_kinematic)
  ~seed_base    added to the per-trial seed (default 0)
  ~overrides    dict of person overrides applied to every trial (as in a request's overrides)
  ~mode, ~start_delay_s, ~end_x, ~step_at_x, ~step_speed_factor, ~sway_tau_s
                shortcuts for the same knobs (see hearing_pass.person_sim.EXTRA_DEFAULTS)
  ~robot_model  model name of the robot, for the spawn-pose check (default moborobo)
  ~limiter_node name of the cmd_vel_limiter node whose parameters are checked against the config
                (default cmd_vel_limiter, resolved in this node's namespace; "" = no check)
Config check: at start-up the node warns when the limiter's max_v / acc_v / dec_v / max_w differ
from robot.v_robot_limit / acc_v / dec_emergency / max_w, and when the robot spawn differs from
robot.start_x/y (launch/experiment_sim.launch has hard-coded fallback defaults; the generated
worlds/experiment_from_config.launch fills them in from the config).
Precedence: config < ~set < ~overrides/~mode... < request overrides < request "person_sim".
"""
from __future__ import annotations

import json
import math
import os
import sys
import threading

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "src"))

import rospy  # noqa: E402
from gazebo_msgs.msg import ModelState, ModelStates  # noqa: E402
from geometry_msgs.msg import PointStamped  # noqa: E402
from std_msgs.msg import String  # noqa: E402

from hearing_pass import conventions as conv  # noqa: E402
from hearing_pass import person_sim as ps  # noqa: E402
from hearing_pass.config import ConfigError, load_config, parse_set_args  # noqa: E402
from hearing_pass.io_formats import event_to_json, make_event  # noqa: E402

KNOB_PARAMS = ("mode", "start_delay_s", "end_x", "step_at_x", "step_speed_factor", "sway_tau_s")


def _split_set(value):
    if value is None or value == "":
        return []
    if isinstance(value, (list, tuple)):
        return [str(v) for v in value if str(v).strip()]
    return [s for s in str(value).replace(",", " ").split() if s]


class PersonModelNode(object):
    def __init__(self):
        cfg_path = rospy.get_param("~config", "") or None
        self.cfg = load_config(cfg_path, overrides=parse_set_args(_split_set(rospy.get_param("~set", ""))))
        self.rate = float(rospy.get_param("~rate", 50.0))
        self.model = rospy.get_param("~model_name", "person_kinematic")
        self.robot_model = rospy.get_param("~robot_model", "moborobo")
        self.limiter_node = str(rospy.get_param("~limiter_node", "cmd_vel_limiter") or "")
        self.seed_base = int(rospy.get_param("~seed_base", 0))
        base = dict(rospy.get_param("~overrides", {}) or {})
        for k in KNOB_PARAMS:
            if rospy.has_param("~" + k):
                v = rospy.get_param("~" + k)
                if v not in ("", None):
                    base[k] = v
        self.base_overrides = base
        # check once that the defaults are usable (raises ConfigError otherwise)
        ps.person_params(self.cfg, self.base_overrides)

        self.lock = threading.Lock()
        self.requests = {}            # trial_id -> request dict
        self.trial_id = None
        self.sim = self._idle_sim()
        self.last_t = None
        self.spawn_checked = False

        self.pub_state = rospy.Publisher("/gazebo/set_model_state", ModelState, queue_size=1)
        self.pub_pose = rospy.Publisher("/person_pose", PointStamped, queue_size=10)
        self.pub_event = rospy.Publisher("/hri/events", String, queue_size=50)
        rospy.Subscriber("/hri/trial_request", String, self.on_request, queue_size=10)
        rospy.Subscriber("/hri/events", String, self.on_event, queue_size=100)
        rospy.Subscriber("/gazebo/model_states", ModelStates, self.on_model_states, queue_size=1)
        rospy.loginfo("person_model (SIM-ONLY, illustrative person_sim values): model %s, %.0f Hz, "
                      "base overrides %s", self.model, self.rate, self.base_overrides)
        self._check_limiter()

    # ------------------------------------------------------------------ helpers
    def _idle_sim(self, overrides=None):
        p = ps.person_params(self.cfg, overrides if overrides is not None else self.base_overrides,
                             ignore_unknown=True)
        return ps.PersonSim(p, 0, trial_type="idle")

    def _publish_event(self, t, name, **extra):
        ev = make_event(t, self.trial_id, name, **extra)
        self.pub_event.publish(String(data=event_to_json(ev)))

    def _overrides_for(self, request, trial_id):
        ov = dict(self.base_overrides)
        req_ov = request.get("overrides") or {}
        if isinstance(req_ov, dict):
            ov.update(req_ov)
        extra = request.get("person_sim") or {}
        if isinstance(extra, dict):
            ov.update(extra)
        return ov

    # ------------------------------------------------------------------ callbacks
    def on_request(self, msg):
        try:
            req = json.loads(msg.data)
        except ValueError:
            rospy.logwarn("person_model: trial_request is not JSON: %r", msg.data[:200])
            return
        if isinstance(req, dict) and req.get("trial_id"):
            with self.lock:
                self.requests[str(req["trial_id"])] = req
                if len(self.requests) > 200:
                    self.requests.pop(next(iter(self.requests)))

    def _warn_mismatches(self, problems):
        for m in problems:
            rospy.logwarn("person_model: CONFIG MISMATCH: %s. Trials will not match the config: "
                          "run make_corridor.py --from-config --human kinematic and launch "
                          "worlds/experiment_from_config.launch.", m)

    def _check_limiter(self):
        """Compare the cmd_vel_limiter parameters (set by roslaunch) with the config."""
        if not self.limiter_node:
            return
        limiter = {}
        for k in ps.LIMITER_ARGS:
            name = self.limiter_node.rstrip("/") + "/" + k
            if rospy.has_param(name):
                limiter[k] = rospy.get_param(name)
        if not limiter:
            rospy.loginfo("person_model: no %s parameters found (limiter off?), drive limits not "
                          "checked", self.limiter_node)
            return
        problems = ps.sim_setup_mismatches(self.cfg, limiter=limiter)
        self._warn_mismatches(problems)
        if not problems:
            rospy.loginfo("person_model: %s limits match the config (%s)", self.limiter_node,
                          ", ".join("%s %s" % (k, limiter[k]) for k in ps.LIMITER_ARGS if k in limiter))

    def on_model_states(self, msg):
        if self.spawn_checked:
            return
        for name, pose in zip(msg.name, msg.pose):
            if name == self.robot_model:
                self.spawn_checked = True
                self._warn_mismatches(ps.sim_setup_mismatches(
                    self.cfg, robot_xy=(pose.position.x, pose.position.y)))

    def on_event(self, msg):
        try:
            ev = json.loads(msg.data)
        except ValueError:
            return
        if not isinstance(ev, dict):
            return
        name = ev.get("event")
        if name == "person_response":
            return
        tid = ev.get("trial_id")
        t = float(ev.get("t", rospy.get_time()))
        with self.lock:
            if name == "trial_request":
                req = ev.get("request") if isinstance(ev.get("request"), dict) else ev
                if tid:
                    self.requests.setdefault(str(tid), req)
            elif name == "trial_start":
                self._start_trial(ev, t)
            elif name == "message_onset" and tid == self.trial_id and self.sim is not None:
                msg_code, side = None, None
                sid = ev.get("stimulus_id")
                if sid:
                    try:
                        msg_code, side = conv.parse_stimulus_id(sid)
                    except ValueError:
                        pass
                try:
                    self.sim.on_message_onset(t, msg_code, side)
                except ValueError as e:
                    rospy.logerr("person_model: cannot react to message_onset: %s", e)
            elif name == "trial_end" and tid == self.trial_id and self.sim is not None:
                if not self.sim.reported:
                    responded = self.sim.response_due(t)
                    self._publish_event(t, "person_response", **self.sim.response_event(responded))

    def _start_trial(self, ev, t):
        tid = str(ev.get("trial_id"))
        req = self.requests.get(tid, {})
        ov = self._overrides_for(req, tid)
        try:
            p = ps.person_params(self.cfg, ov, ignore_unknown=True)
        except (ConfigError, KeyError, ValueError) as e:
            rospy.logerr("person_model: bad person overrides for %s (%s); using the defaults", tid, e)
            p = ps.person_params(self.cfg, self.base_overrides, ignore_unknown=True)
        if p.get("ignored_overrides"):
            rospy.logwarn("person_model: ignored unknown override keys %s", p["ignored_overrides"])
        msg = ev.get("message", req.get("message"))
        side = ev.get("side", req.get("side"))
        ttype = ev.get("type", req.get("type", "robot"))
        seed = ps.trial_seed(tid, self.seed_base)
        try:
            sim = ps.PersonSim(p, seed, message=msg, side=side, trial_type=ttype, trial_id=tid)
        except ValueError as e:
            rospy.logerr("person_model: cannot start trial %s: %s", tid, e)
            return
        sim.start_walking(t + p["start_delay_s"])
        self.trial_id = tid
        self.sim = sim
        rospy.loginfo("person_model: trial %s %s %s/%s seed %d v_h %.3f mode %s, walking at t=%.2f",
                      tid, ttype, msg, side, sim.seed, sim.v_h, sim.mode, sim.t_walk)

    # ------------------------------------------------------------------ main loop
    def _reset(self):
        with self.lock:
            self.trial_id = None
            self.sim = self._idle_sim()
        rospy.loginfo("person_model: simulation reset, person back at the start")

    def step(self):
        now = rospy.get_time()
        if self.last_t is not None and now < self.last_t - 0.2:
            self._reset()
        self.last_t = now
        with self.lock:
            sim = self.sim
            x, y, vx, vy = sim.state(now)
            due = sim.response_due(now)
            if due:
                self._publish_event(sim.t_response, "person_response", **sim.response_event(True))
        yaw = math.atan2(vy, vx) if (abs(vx) + abs(vy)) > 1e-3 else 0.0
        s = ModelState()
        s.model_name = self.model
        s.reference_frame = "world"           # Gazebo world frame = corridor frame
        s.pose.position.x, s.pose.position.y, s.pose.position.z = x, y, 0.0
        s.pose.orientation.z = math.sin(yaw / 2.0)
        s.pose.orientation.w = math.cos(yaw / 2.0)
        self.pub_state.publish(s)
        p = PointStamped()
        p.header.stamp = rospy.Time.from_sec(now) if now > 0 else rospy.Time.now()
        p.header.frame_id = "corridor"
        p.point.x, p.point.y, p.point.z = x, y, 0.0
        self.pub_pose.publish(p)

    def spin(self):
        r = rospy.Rate(self.rate)
        while not rospy.is_shutdown():
            self.step()
            try:
                r.sleep()
            except rospy.ROSTimeMovedBackwardsException:
                self._reset()
                self.last_t = None
                r = rospy.Rate(self.rate)
            except rospy.ROSInterruptException:
                break


def main():
    rospy.init_node("person_model")
    try:
        node = PersonModelNode()
    except ConfigError as e:
        rospy.logfatal("person_model: %s", e)
        sys.exit(1)
    node.spin()


if __name__ == "__main__":
    main()
